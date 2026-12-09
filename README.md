# UFOS: University Fleet Optimization System

UFOS is a multi-depot Capacitated Vehicle Routing Problem with Time Windows engine built to route 4,400+ university students across 11 depots and 250 buses in Delhi NCR. It pairs a self-hosted OSRM v6 road-network engine using a custom bus Lua profile with a Google OR-Tools solver, a FastAPI backend, and a Next.js and Leaflet operations dashboard.

> **Live hosting note.** No live instance is currently deployed because self-hosted OSRM MLD graph memory requirements exceed low-tier VPS RAM limits. System architecture, solver internals, and expected interface outputs are documented below.

## Interface and outputs

![UFOS optimized route map](./docs/route-map.png)
*Multi-depot bus route geometries, stop assignments, and coverage breakdown rendered on PMTiles vector maps.*

![UFOS operations dashboard](./docs/dashboard.png)
*Fleet readiness checklist, stop and demand inventory, and OSRM matrix build status.*

## System architecture

```mermaid
flowchart LR
    Web["Next.js Web UI :3000<br/>Leaflet + PMTiles"] -->|REST JSON /api| API["FastAPI Backend :8000<br/>Uvicorn 4 workers"]
    API -->|asyncpg| DB[("PostgreSQL :5432<br/>Stops, Fleet, Plans")]
    API -->|HTTP /table and /route| OSRM["OSRM v6 MLD :5000<br/>routing/bus.lua"]
    API -->|asyncio.to_thread| Solver["Google OR-Tools<br/>CVRPTW Solver"]
```

In `docker-compose.yml`, the `osrm` container exposes port `5000` and the `api` container exposes port `8000` with `OSRM_URL=http://osrm:5000`. PostgreSQL runs on port `5432` via `DATABASE_URL`, and the Next.js frontend runs on port `3000` talking to FastAPI through `NEXT_PUBLIC_API_URL`.

## Core engineering and solver design

### CVRPTW formulation in OR-Tools

The solver in [`api/services/optimizer.py`](api/services/optimizer.py) constructs an integrated multi-depot routing graph with `2 + S` nodes, where node `0` is a `VIRTUAL_SOURCE`, node `1` is `CAMPUS_NODE`, and nodes `2..S+1` are active student stops. Physical depots are not added as routing nodes.

- **Virtual start node.** Every bus starts at node `0` and ends at node `1`. For each stop, `time_np[0, stop]` and `cost_np[0, stop]` take the minimum travel duration and distance across all physical depots in the matrix. After solving, the backend assigns each active bus to the physical depot closest in road distance to its first visited stop.
- **Bus capacities and split delivery.** `Capacity` uses `AddDimensionWithVehicleCapacity` with per-bus seat counts, defaulting to `max_bus_capacity = 50` in `api/config.py`. When `enable_split_delivery` is true, `_split_stop_demand` divides stops above 50 students into chunks of up to 50 seats so multiple buses can serve dense stops.
- **Time windows and ride duration.** `Time` adds a transit dimension with `time_dimension_slack = 30` min and an upper bound of `max_ride_time_min = 350` min. Each vehicle end node enforces `CumulVar(End(i)).SetRange(0, deadline_min)` against `arrival_deadline`, defaulting to `08:45`.
- **Penalties and infeasibility.** Every stop node registers a disjunction with `drop_penalty = 100000` so constrained stops are dropped cleanly instead of failing the run. Each used bus incurs `fixed_vehicle_cost = 10000`, unreachable OSRM pairs receive `PENALTY = 10000000`, and `optimizer_service` runs a pre-solve capacity check returning HTTP `422` if total demand exceeds fleet seats.
- **Search configuration and DB isolation.** `api/config.py` sets `first_solution_strategy = "CHRISTOFIDES"`, `local_search_metaheuristic = "CROSS"` with `GUIDED_LOCAL_SEARCH` fallback in `getattr`, and `optimization_timeout_sec = 3600`. The database session closes before `asyncio.to_thread` executes `_solve_cvrptw`, then opens a fresh session to persist the `RoutePlan`.

### Custom OSRM v6 Lua bus profile

The routing engine runs `ghcr.io/project-osrm/osrm-backend:v6.0.0` with `--algorithm mld` and `--max-table-size 1000`, compiled against [`routing/bus.lua`](routing/bus.lua).

- **Vehicle dimensions and barriers.** Enforces `vehicle_height = 3.5` m, `vehicle_width = 2.55` m, `vehicle_length = 12.0` m, and `vehicle_weight = 15000` kg via `WayHandlers.handle_height`, `handle_width`, `handle_length`, and `handle_weight`, plus `height_restrictor` node checks. Applies a `60` s penalty on `gate` and `lift_gate` barriers.
- **Turn and service-road penalties.** Sets `u_turn_penalty = 40` s and `turn_penalty = 12` s. Sets `service_penalties = 0.3` on `alley`, `parking`, `parking_aisle`, `driveway`, `drive-through`, and `drive-thru` ways.
- **Access rules and exclusions.** Whitelists `bus` and `psv` tags at top priority in `access_tags_hierarchy`. Excludes `area`, `reversible`, `impassable`, `hov_lanes`, `steps`, `construction`, and `proposed` in `avoid`, blocks `emergency_access` ways, and blacklists `private`, `agricultural`, `forestry`, `emergency`, `customers`, `delivery`, and `destination` access tags.
- **Speed caps.** Caps speeds at `80` km/h on `motorway`, `60` on `trunk`, `50` on `primary`, `40` on `secondary`, `35` on `tertiary`, `25` on `unclassified`, `20` on `residential`, `15` on `service`, and `10` on `living_street`, with surface, tracktype, and smoothness reductions.
- **Table vs. route calls.** In [`api/services/osrm.py`](api/services/osrm.py), `get_table` calls `/table/v1/driving` with `annotations=duration,distance` for `[campus, ...stops, ...depots]`, batching coordinate matrices above 100 nodes into `80 x 80` blocks. Post-solve, `_process_road_accurate_routes` calls `/route/v1/driving` with `overview=full` and `geometries=geojson` per bus route `[depot, ...stops, campus]` in parallel, then walks legs backward from `arrival_deadline` to compute stop arrival times.

### Data model and core API endpoints

SQLAlchemy 2.0 models in `api/models/` define `Stop`, `Depot`, `Bus`, `Demand`, `UserDemand`, `DistanceMatrix`, `RoutePlan`, and NextAuth-compatible auth tables `User`, `Account`, `Session`, and `VerificationToken`.

| Method | Route | Purpose |
| :--- | :--- | :--- |
| `GET` | `/api/health` | Service liveness check |
| `POST` | `/api/auth/register`, `/api/auth/login` | Register user or issue HS256 JWT |
| `GET/POST/PUT/DELETE` | `/api/stops`, `/api/buses`, `/api/depots`, `/api/demand` | Fleet, depot, stop, and demand CRUD with `/bulk` imports |
| `POST` | `/api/demand/student` | Submit or update per-student stop selection |
| `GET` | `/api/dashboard/summary` | Unified SQL summary for counts, stops, and latest matrix |
| `GET` | `/api/demand-map/analysis` | Latest matrix, active stops, depots, and 500 m clusters |
| `POST` | `/api/demand-map/build-matrix` | Query OSRM `/table` and store `DistanceMatrix` |
| `GET` | `/api/generate-routes/ready`, `/status` | Check prerequisites and active solver lock |
| `POST` | `/api/generate-routes/run` | Run OR-Tools CVRPTW, fetch OSRM geometries, save `RoutePlan` |
| `GET/DELETE` | `/api/routes/`, `/history`, `/latest`, `/{id}` | List, inspect, or delete saved route plans |

## Tech stack

| Layer | Technologies |
| :--- | :--- |
| Frontend | Next.js 15, React 19, TypeScript 5.8, TanStack Query 5, TanStack Table 8, Leaflet 1.9, Protomaps PMTiles 4.3, Tailwind CSS v4, Radix UI, NextAuth v5 beta, Biome 2.2 |
| Backend and DB | Python 3.11, FastAPI 0.117, Uvicorn 0.36, SQLAlchemy 2.0 async, `asyncpg` 0.30, Alembic 1.16, Pydantic 2.11, PostgreSQL |
| Routing and optimization | Google OR-Tools 9.12, NumPy 1.26, OSRM Backend v6.0.0 with MLD and custom Lua profile, `httpx` 0.28 |
| Infrastructure | Docker, Docker Compose, GitHub Actions, `appleboy/ssh-action` |

## Repository structure

```text
.
├── .github/workflows/deploy-backend.yml   # SSH VPS auto-deploy for api/ and compose changes
├── api/
│   ├── config.py                          # Pydantic settings and OR-Tools solver knobs
│   ├── main.py                            # FastAPI entrypoint and router registration
│   ├── migrate.py                         # Schema patch for user role and user_demand table
│   ├── migrations/                        # Alembic async migration environment and revisions
│   ├── models/                            # SQLAlchemy ORM models
│   ├── routers/                           # REST endpoints under /api
│   └── services/                          # optimizer.py, osrm.py, clustering.py, auth.py
├── data/raw/                              # Source CSVs: stops, depots, buses, demand
├── routing/bus.lua                        # Custom OSRM v6 bus profile
├── scripts/                               # setup_osrm.sh, start_osrm.sh, data generators
├── web/src/                               # Next.js App Router dashboard, maps, auth, API client
└── docker-compose.yml                     # OSRM v6 and FastAPI service definitions
```

## Local setup and OSRM pre-processing

1. **Configure environment files.** Copy `api/.env.example` to `api/.env` and `web/.env.example` to `web/.env`.

```bash
cp api/.env.example api/.env
cp web/.env.example web/.env
```

Required variables in `api/.env`: `DATABASE_URL`, `JWT_SECRET`, `OSRM_URL`, and `DEBUG`. Required variables in `web/.env`: `NEXT_PUBLIC_API_URL`, `AUTH_SECRET`, and `DATABASE_URL`.

2. **Pre-process OpenStreetMap data for OSRM.** Place `india.osm.pbf` in `data/osm/`. On Windows with WSL, `wsl bash scripts/setup_osrm.sh` installs dependencies, builds OSRM, and runs the pipeline automatically. Manual commands from the repository root:

```bash
osmium extract -b 76.5,27.83,77.65,28.98 data/osm/india.osm.pbf -o data/osm/ncr.osm.pbf --overwrite
cp routing/bus.lua .osrm-backend/profiles/bus.lua
osrm-extract -p .osrm-backend/profiles/bus.lua data/osm/ncr.osm.pbf
osrm-partition data/osm/ncr.osrm
osrm-customize data/osm/ncr.osrm
```

Copying `routing/bus.lua` into `.osrm-backend/profiles/` lets OSRM resolve the `lib/` helper modules referenced at the top of the profile.

3. **Run database migrations.** FastAPI checks database connectivity on startup without running Alembic automatically. Apply migrations from `api/`:

```bash
cd api
alembic upgrade head
python migrate.py
```

4. **Start services.** Launch OSRM and FastAPI with Docker Compose, then start the Next.js frontend:

```bash
docker compose up -d
cd web && bun install && bun dev
```

Local service endpoints:
- Next.js web app: `http://localhost:3000`
- FastAPI backend and OpenAPI docs: `http://localhost:8000` and `http://localhost:8000/docs`
- OSRM routing server: `http://localhost:5000`

## Deployment and CI/CD

- **Trigger.** `.github/workflows/deploy-backend.yml` runs on pushes to `main` that modify `api/**` or `docker-compose.yml`.
- **VPS rollout.** Uses `appleboy/ssh-action@v1.0.3` with `VPS_IP`, `VPS_USER`, and `SSH_PRIVATE_KEY` secrets to SSH into the server, `git pull origin main`, rebuild only the API service with `docker compose up -d --build api`, and run `docker image prune -f`.
