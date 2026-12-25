# SwarmSim

`swarm_sim` is a C++17 [catkin](https://wiki.ros.org/catkin) library that simulates multi-floor warehouse / ASRS bin routing and robot dispatch on top of [`DecentralizedPathAuction`](https://github.com/wzli/DecentralizedPathAuction). It generates randomized 3D grid maps connected by shared elevators, plans conflict-aware bin paths in parallel, derives a dependency-ordered execution sequence, dispatches robots to move bins in chunks across stages, exports CSV snapshots, and provides a 3D matplotlib script for inspecting each stage.

## Overview & Architecture

`BinRouter::solve` orchestrates the end-to-end simulation pipeline:

1. **Map generation (`MapGen`)**: Builds a 3D grid of `cols × rows × floors` nodes with 4-connected planar edges (`±col`, `±row`) on each floor. Elevator locations `(col, row)` share a single `Node::NO_STOPPING` node at `z = 0` (`custom_data = (void*) 1`) referenced by every floor so paths can transition across floors. Remaining nodes are shuffled with `std::mt19937` seeded from `std::random_device` and assigned to up to `n_bins` bins and `n_bots` robots.
2. **Bin path planning (`BinRouter::generateBinPaths`)**: Validates each `BinRequest` (bin ID in range, destination node exists, `state < Node::NO_PARKING`), keeps unrequested bins at their current positions, and invokes `MultiPathPlanner` with `customTravelTime` (2D Manhattan distance, or `1.0f` for adjacent steps, plus `elevator_duration` when exiting an elevator or changing floors). Stationary bins use `blocking_fallback_cost`; moving bins use `fallback_cost`.
3. **Dependency ordering (`BinRouter::generateTraversalOrder`)**: Performs a stack-based traversal over higher-bid dependencies from `node->auction.getHigherBid(visit->price)` for paths whose `blocked_progress < path.size()`, producing an execution order containing non-trivial bin paths (`path.size() > 1`).
4. **Chunked robot dispatch (`BinRouter::generateRobotPaths`)**: Processes the traversal order in chunks of up to `_map.bots.size()`. For each chunk, it builds a fresh empty `MapGen` graph (`n_bins = 0`, `n_bots = 0`), sets the chunk's bin start positions as candidate destinations, and plans robot routes with `MultiPathPlanner`. When `dst_candidates.size() < _map.bots.size()`, it divides `fallback_cost` by `5` and multiplies `price_increment` by `10` to curb excessive bidding competition. On `PathSearch::SUCCESS`, both the robot and its assigned bin advance to the bin's destination; on `PathSearch::FALLBACK_DIVERTED`, the robot advances to its diverted node.
5. **Parallel coordination (`MultiPathPlanner`)**: Spawns up to `n_threads` workers (clamped to `requests.size()`; defaults to `std::thread::hardware_concurrency()`) sharing a `PathSync` protected by `std::shared_mutex` (shared lock for `replan`, unique lock for `updatePath` and convergence checks). Planning stops when `rounds * requests.size()` steps are exhausted, a search error `> PathSearch::ITERATIONS_REACHED` occurs, or all paths satisfy `checkWaitStatus` (`PathSync::SUCCESS`, or `PathSync::REMAINING_DURATION_INFINITE` when `allow_indefinite_block` is `true`) with no stale fallback paths.
6. **CSV export & visualization**: Writes entity positions and paths for stage `0` (initial bin routes) and each dispatch stage (`1..N`) to `save_file` for plotting with [`plot.py`](plot.py).

```mermaid
flowchart LR
    MapGen["MapGen (3D grid and shared elevators)"] --> BinRouter["BinRouter (bin routing, traversal order, chunking)"]
    BinRouter --> MultiPathPlanner["MultiPathPlanner (parallel PathPlanner threads)"]
    MultiPathPlanner <--> DPA["DecentralizedPathAuction (Graph, PathSearch, PathSync)"]
    MultiPathPlanner --> BinRouter
    BinRouter --> CSV["CSV Output (stage, type, id, x, y, z, t)"]
    CSV --> Plot["plot.py (3D matplotlib visualization)"]
```

## Key Components

| Header | Namespace | Symbol | Description |
| --- | --- | --- | --- |
| [`include/swarm_sim/map_gen.hpp`](include/swarm_sim/map_gen.hpp) | `swarm_sim` | `MapGen` | Builds the 3D `Graph` with shared elevator nodes and randomly places `bins` and `bots` (`elevators`, `bins`, `bots`, `graph`). |
| [`include/swarm_sim/map_gen.hpp`](include/swarm_sim/map_gen.hpp) | `swarm_sim` | `MapGen::Config` | Grid and placement parameters: `rows`, `cols`, `floors`, `n_bins`, `n_bots`, and `elevators` (`std::vector<std::pair<size_t, size_t>>`). |
| [`include/swarm_sim/path_planner.hpp`](include/swarm_sim/path_planner.hpp) | `decentralized_path_auction` | `PathPlanner` | Single-agent wrapper around `PathSearch` and `Path` providing `plan(args, dst, duration = FLT_MAX)`, `replan(args)` (with one cost-estimate reset retry on failure `> PathSearch::FALLBACK_DIVERTED`), `getPathSearch()`, `getPath()`, and `getId()`. |
| [`include/swarm_sim/path_planner.hpp`](include/swarm_sim/path_planner.hpp) | `decentralized_path_auction` | `PathPlanner::PlanArgs` | Per-agent planning arguments: `src` (`Nodes`), `iterations` (`size_t`), and `fallback_cost` (`float`). |
| [`include/swarm_sim/path_planner.hpp`](include/swarm_sim/path_planner.hpp) | `decentralized_path_auction` | `MultiPathPlanner` | Multi-threaded planner running `PathPlanner` instances against a shared `PathSync` (`plan(config, requests)`, `getPathSync()`, `getResults()`). |
| [`include/swarm_sim/path_planner.hpp`](include/swarm_sim/path_planner.hpp) | `decentralized_path_auction` | `MultiPathPlanner::Config` | Thread-pool settings: `rounds` (`size_t`), `n_threads` (`std::thread::hardware_concurrency()`), and `allow_indefinite_block` (`true`). |
| [`include/swarm_sim/path_planner.hpp`](include/swarm_sim/path_planner.hpp) | `decentralized_path_auction` | `MultiPathPlanner::Request` / `Result` | Request bundles `dst`, `duration`, `PathSearch::Config`, and `PathPlanner::PlanArgs`; result stores `search_error` and `sync_error`. |
| [`include/swarm_sim/bin_router.hpp`](include/swarm_sim/bin_router.hpp) | `swarm_sim` | `BinRouter` | High-level coordinator exposing `solve(requests, save_file)` and `getMap()` (const and non-const). |
| [`include/swarm_sim/bin_router.hpp`](include/swarm_sim/bin_router.hpp) | `swarm_sim` | `BinRouter::Config` | Simulation parameters: `elevator_duration`, `fallback_cost`, `blocking_fallback_cost`, `iterations`, `planner_config`, and `map_gen_config`. |
| [`include/swarm_sim/bin_router.hpp`](include/swarm_sim/bin_router.hpp) | `swarm_sim` | `BinRouter::BinRequest` | Destination request for a bin: `bin_id`, `col`, `row`, `floor`. |
| [`include/swarm_sim/bin_router.hpp`](include/swarm_sim/bin_router.hpp) | `swarm_sim` | `BinRouter::Error` | Return codes: `SUCCESS`, `FILE_OPEN_FAIL`, `REQUEST_BIN_ID_OUT_OF_RANGE`, `REQUEST_BIN_NODE_NOT_FOUND`, `REQUEST_BIN_NODE_NOT_PARKABLE`, `GENERATE_BIN_PATHS_FAIL`, `GENERATE_ROBOT_PATHS_FAIL`. |
| [`include/swarm_sim/bin_router.hpp`](include/swarm_sim/bin_router.hpp) | `swarm_sim` | `BinRouter::DataEntryType` | CSV row type identifiers: `ELEVATOR` (`0`), `BIN` (`1`), `ROBOT` (`2`), `PATH` (`3`). |

## Requirements

Declared in [`CMakeLists.txt`](CMakeLists.txt), [`package.xml`](package.xml), and imported by [`plot.py`](plot.py):

- **C++17** compiler (built with `-Wall -Wextra -Wpedantic -Wshadow`)
- **CMake** >= 3.0.2
- **catkin** (`<buildtool_depend>catkin</buildtool_depend>`)
- **`decentralized_path_auction`** ([`wzli/DecentralizedPathAuction`](https://github.com/wzli/DecentralizedPathAuction)) — required catkin component
- **GoogleTest (`gtest`)** — required when `CATKIN_ENABLE_TESTING` is enabled (`catkin_add_gtest`)
- **Python 3**, **`numpy`**, and **`matplotlib`** (including `mpl_toolkits.mplot3d`) — for [`plot.py`](plot.py)
- **`clang-format`** (optional) — for [`autoformat.sh`](autoformat.sh)

## Build & Run

Clone `decentralized_path_auction` and `swarm_sim` into a catkin workspace's `src/` directory, then build the library and source the workspace:

```bash
# Using catkin_tools
catkin build swarm_sim
source devel/setup.bash
```

Or with `catkin_make`:

```bash
catkin_make --pkg swarm_sim
source devel/setup.bash
```

[`CMakeLists.txt`](CMakeLists.txt) defines the `swarm_sim` library target (`src/map_gen.cpp`, `src/bin_router.cpp`, `src/path_planner.cpp`) and, when `CATKIN_ENABLE_TESTING` is enabled, the `test_swarm_sim` gtest target (`tests/test.cpp`). There is no standalone CLI executable and no `install(...)` rules are configured.

To run the built-in simulation example and generate `bin_routes.csv` in your current working directory, build and run `test_swarm_sim` directly (see [Testing](#testing)).

## Usage & Visualization

### Library Usage

Configure `BinRouter::Config` and call `BinRouter::solve(requests, save_file)`, as shown in [`tests/test.cpp`](tests/test.cpp):

```cpp
#include <swarm_sim/bin_router.hpp>

using namespace swarm_sim;

BinRouter::Config config;
config.elevator_duration = 10.0f;
config.fallback_cost = 5000;
config.blocking_fallback_cost = 10.0f;
config.iterations = 100000;

config.planner_config.rounds = 1000;
config.planner_config.n_threads = 8;
config.planner_config.allow_indefinite_block = false;

config.map_gen_config.rows = 10;
config.map_gen_config.cols = 10;
config.map_gen_config.floors = 3;
config.map_gen_config.n_bins = 200;
config.map_gen_config.n_bots = 5;
config.map_gen_config.elevators = {{0, 0}, {0, 9}, {9, 0}, {9, 9}};

BinRouter bin_router(std::move(config));
BinRouter::Error err = bin_router.solve(
    {
        {0, 3, 0, 0},
        {1, 6, 0, 0},
        {2, 3, 0, 1},
        {3, 6, 0, 1},
    },
    "bin_routes.csv");
```

### CSV Output Format

[`src/bin_router.cpp`](src/bin_router.cpp) writes CRLF-terminated rows with header:

```csv
stage, type, id, x, y, z, t
```

| Column | Index | Description |
| --- | --- | --- |
| `stage` | `0` | `0` for initial bin routes; `1, 2, ...` for each chunked robot-dispatch stage. |
| `type` | `1` | `BinRouter::DataEntryType`: `0` = `ELEVATOR`, `1` = `BIN`, `2` = `ROBOT`, `3` = `PATH`. |
| `id` | `2` | Entity or path ID. On dispatch stages (`>= 1`), saved bin paths are offset by `bin_id + _map.bots.size()` to stay distinct from robot path IDs. |
| `x`, `y` | `3`, `4` | Grid column (`col`) and row (`row`). |
| `z` | `5` | Floor index. Elevator entity rows are emitted with `z = 0`; elevator path visits emit rows for the adjacent previous/next floors. |
| `t` | `6` | `0` for entity rows. For `PATH` rows, derived from the visit's bid rank (`rank = std::distance(bids.find(visit->price), bids.end()) - 1`): `0.25 + rank` for bin paths (`under = false`) and `-0.25 - rank` for robot paths (`under = true`). |

Only paths with `path.size() >= 2` are written by `savePaths`.

### Visualizing with `plot.py`

[`plot.py`](plot.py) takes two required positional arguments:

```bash
python3 plot.py <data> <stage>
```

- `data`: Path to the CSV file generated by `BinRouter::solve` (e.g., `bin_routes.csv`).
- `stage`: 0-based index into the sorted array of unique `stage` values in the CSV (for example, `0` for the initial bin-routing stage, `1` for the first robot-dispatch stage).

Example:

```bash
python3 plot.py bin_routes.csv 0
```

`plot.py` opens one interactive 3D matplotlib window per unique floor (`Floor 0`, `Floor 1`, ...):

- **Elevators** (`type == 0`): purple triangles (`^`), drawn on every floor figure.
- **Bins** (`type == 1`): tan squares (`s`), labeled with their ID at `t = 0`.
- **Robots** (`type == 2`): red circles (`o`), labeled with their ID at `t = 0`.
- **Paths** (`type == 3`): 3D `quiver` arrows along `(x, y, t)` for paths with more than one point on that floor, colored cyclically from a 10-color palette by `path_id`.

> Note: [`plot.py`](plot.py) calls `ax.set_zlim3d(0)` on the `t` axis, so robot path segments written with negative `t` (`-0.25 - rank`) fall below the default lower axis limit. Interactive stage-cycling handlers (`prev_plot` / `next_plot`) are present in the file, with their `NavigationToolbar2` bindings commented out.

## Project Structure

| Path | Purpose |
| --- | --- |
| [`CMakeLists.txt`](CMakeLists.txt) | CMake/catkin build configuration (C++17, warning flags, `swarm_sim` library, `test_swarm_sim` gtest target). |
| [`package.xml`](package.xml) | Catkin package manifest (format 2) declaring `catkin` and `decentralized_path_auction` dependencies. |
| [`include/swarm_sim/map_gen.hpp`](include/swarm_sim/map_gen.hpp) | `MapGen` and `MapGen::Config` declarations. |
| [`include/swarm_sim/bin_router.hpp`](include/swarm_sim/bin_router.hpp) | `BinRouter`, `Config`, `BinRequest`, `Error`, and `DataEntryType` declarations. |
| [`include/swarm_sim/path_planner.hpp`](include/swarm_sim/path_planner.hpp) | `PathPlanner` and `MultiPathPlanner` declarations (in `namespace decentralized_path_auction`). |
| [`src/map_gen.cpp`](src/map_gen.cpp) | 3D grid graph construction, shared elevator node setup, and random bin/robot placement. |
| [`src/bin_router.cpp`](src/bin_router.cpp) | Request validation, bin/robot route planning, dependency traversal ordering, travel-time function, and CSV export. |
| [`src/path_planner.cpp`](src/path_planner.cpp) | Single-agent replanning retry logic and multi-threaded `PathSync` coordination loop. |
| [`tests/test.cpp`](tests/test.cpp) | GoogleTest suite (`map_gen.generate`) running a 10×10×3 simulation with 200 bins, 5 robots, 4 elevators, and 4 bin requests. |
| [`plot.py`](plot.py) | Python 3 matplotlib 3D visualizer for CSV stage snapshots. |
| [`autoformat.sh`](autoformat.sh) | Runs `clang-format` in parallel across C/C++ headers and sources using `.clang-format`. |
| [`.clang-format`](.clang-format) | Google-based formatting style (4-space indent, 100-column limit, left pointer alignment). |
| [`.gitignore`](.gitignore) | Ignores `build/`, editor swap/backup files, and Python bytecode. |
| [`README.md`](README.md) | Project documentation. |

## Testing

[`CMakeLists.txt`](CMakeLists.txt) registers `test_swarm_sim` via `catkin_add_gtest` when `CATKIN_ENABLE_TESTING` is enabled. [`tests/test.cpp`](tests/test.cpp) defines a single test case, `map_gen.generate`, which solves a 10×10×3 map (200 bins, 5 robots, 4 corner elevators, 4 bin requests), writes `bin_routes.csv`, and asserts `BinRouter::SUCCESS`.

```bash
# Using catkin_tools
catkin test swarm_sim

# Or using catkin_make
catkin_make run_tests_swarm_sim
```

After building the test target, you can run the gtest binary directly from any directory where you want `bin_routes.csv` written:

```bash
# With catkin_tools (isolated/linked devel) or catkin_make
./devel/lib/swarm_sim/test_swarm_sim --gtest_filter=map_gen.generate
```

## Related Repos

- [`wzli/DecentralizedPathAuction`](https://github.com/wzli/DecentralizedPathAuction) — C++ decentralized auction path-planning library required by `swarm_sim`
- [`wzli/DecentralizedPathAuctionPython`](https://github.com/wzli/DecentralizedPathAuctionPython) — pybind11 Python bindings for `DecentralizedPathAuction`
