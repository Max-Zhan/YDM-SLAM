# Codex Plan: Frontier Exploration + DynRisk Navigation (ROS1 / Noetic)

This repo already publishes YDM-SLAM point clouds (static/dynamic/free) and provides OctoMap + a demo move_base setup. This plan describes how to implement a **frontier-based exploration target selector** and a **Theta\*** global planner that incorporates **unknown constraints**, **dynamic risk**, **semantic static map support**, and **stability/replanning logic**, in a way that matches the current code layout.

> Scope note: this file is written as a “Codex-ready plan”. It is intentionally explicit about files, ROS APIs, defaults, and acceptance checks so an agent can execute it without back-and-forth.

---

## 0) Current Code (What Exists Today)

### Core YDM-SLAM ROS outputs

- Publishes point clouds (camera frame) and pose:
  - `/ydm/static_cloud_cam`
  - `/ydm/dynamic_cloud_cam`
  - `/ydm/free_space_cloud_cam`
  - `/ydm/static_semantic_cloud_cam` (already present; static + high-confidence semantic points)
  - `/ydm/camera_pose`
- Implementation: `src/RosBridge.cc`, `include/RosBridge.h`

### ROS workspace packages

- `ros_ws/src/ydm_octomap_bridge`
  - `map_odom_tf_bridge` (bridges `map->odom` using `/ydm/camera_pose` + TF `odom->camera`): `ros_ws/src/ydm_octomap_bridge/src/map_odom_tf_bridge.cpp`
  - `dynprob_grid_mapper` publishes simple 2D grids and a frontier marker:
    - `/ydm/global_static` (OccupancyGrid: 0–100, unknown=-1)
    - `/ydm/global_dyn` (OccupancyGrid: 0–100, unknown=-1)
    - `/ydm/global_costmap` (OccupancyGrid: mixes static + weak dyn penalty)
    - `/ydm/local_costmap` (OccupancyGrid: samples global; blocks unknown; hard-blocks `P_dyn >= dyn_block_th`)
    - `/ydm/frontiers` (MarkerArray of raw frontier points; not clustered)
    - Code: `ros_ws/src/ydm_octomap_bridge/src/dynprob_grid_mapper.cpp`
    - Launch integration: `ros_ws/src/ydm_octomap_bridge/launch/ydm_all_in_one.launch`
- `ros_ws/src/ydm_move_base_demo`
  - Demonstration `move_base` using `costmap_2d::VoxelLayer` from point clouds:
    - Launch: `ros_ws/src/ydm_move_base_demo/launch/move_base_ydm_demo.launch`
    - Config: `ros_ws/src/ydm_move_base_demo/config/*.yaml`
  - Note: this demo does **not** consume `/ydm/global_costmap` or `/ydm/local_costmap` yet.

### Semantic OctoMap (already present)

- Launch: `ros_ws/semantic_octomap_server.launch` (ColorOcTree via `octomap_server_node`)
- Input: `/ydm/static_semantic_cloud_cam`
- Outputs are remapped under `/ydm/semantic_*`

---

## 1) Frozen Spec (Decisions 1–7 + Defaults)

These are the “do not change unless explicitly requested” defaults.

### 1) Map spec (two grids)

- Global grid: frame `map`, fixed bounds `80m x 80m`, resolution `0.10m`
- Local grid: frame `odom`, rolling window `20m x 20m`, resolution `0.05m`

### 2) Unknown handling

- Global: unknown is traversable **with hard constraints**:
  - `unknown_ratio_max = 0.20`
  - `max_unk_run <= 1.0m` (at 0.10m/cell => `10 cells`)
  - `unknown_total_max = 3.0m` (at 0.10m/cell => `30 cells`) *(optional if ratio/run already enforced)*
- Local: unknown is **non-traversable** (blocked)

### 3) Dynamic layer

- Exponential decay: `tau_dyn = 2.0s`
- Global: dynamic is weak penalty: `k_dyn_global = 50`
- Local: hard-block: `dyn_block_th = 0.65` (if `P_dyn >= 0.65` => lethal)

### 4) Static layer “forgetting”

- Only within the **active window** (bind `R_active` to local rolling window size)
- Only for **movable semantic classes**
- Exponential forgetting time constant: `tau_forget = 120s`

### 5) Robot footprint + inflation/safety

- Robot: TurtleBot3 Burger rectangle footprint
- Static inflation radius: `r_inflation_static = 0.45m`
- Dynamic extra inflation: `r_inflation_dyn_extra = 0.30m`
  - Dynamic “total safety radius” for dynamic sources: `r_dyn_total = 0.75m`

### 6) Frontier target selection (final)

- Frontier definition: cell is `FREE` and its **8-neighborhood** contains at least one `UNKNOWN`
- Clustering: 8-connected BFS/flood-fill
  - `min_cluster_cells = 15`
- Maintain per-cluster minimal state:
  - stable `cluster_id` (centroid quantization + nearest-neighbor association; handle split/merge)
  - `centroid`
  - `size`
- Goal generation (stance point):
  - From cluster centroid, search a stance point in an annulus:
    - `r_min=0.6m`, `r_max=1.0m`, angular step `15°`
    - Search order: smaller radius first; prefer “forward” direction to reduce jitter
  - Footprint placement check: “inflated costmap is lethal => reject”
  - Goal dynamic check: `max(P_dyn)` around goal must be `<= 0.65`
- Scoring:
  - Compute a **cheap score** for all clusters, keep `Top-K = 6`
  - For Top-K, compute a refined IG via 2D ray-casting (`r_IG = 4.5m`)
  - Global path/planning for evaluation: default `Theta*` (RRT* only as optional switch)
  - Path cost weights:
    - `lambda_dyn = 50`
    - `lambda_unk = 2.0`
- Stability:
  - Target lock: `T_lock = 6s` (no switching to other clusters during lock; same-target replan allowed)
  - Cooldown: `T_cooldown = 20s` (cluster excluded during cooldown)

### 7) Replanning triggers (event-driven + 1Hz fallback)

- Fallback: `1 Hz` replan tick
- Event triggers:
  - Static lethal overlap on current global path: `lethal_coverage_ratio > 5%`
  - Dynamic risk increase: `R_dyn_path_new > 1.5 * R_dyn_path_old`
  - Local planner failures: consecutive failures `N_fail >= 10`
  - Cluster status: target cluster disappears / reached / enters cooldown

---

## 2) Target Architecture (Nodes, Topics, and Responsibilities)

Implement the exploration pipeline as two ROS nodes (recommended to keep responsibilities clean):

### Node A: `dynprob_grid_mapper` (existing, extend)

**Goal**: produce correct global/local grids that already embed:

- static occupancy estimation
- dynamic risk decay
- unknown marking
- inflation (static + dynamic extra) and merging into costmaps

Current file: `ros_ws/src/ydm_octomap_bridge/src/dynprob_grid_mapper.cpp`

**New outputs (add, don’t break existing topics)**:

- `/ydm/global_costmap_inflated` (OccupancyGrid)
- `/ydm/local_costmap_inflated` (OccupancyGrid)
- Optional debug:
  - `/ydm/global_static_inflated` (OccupancyGrid)
  - `/ydm/global_dyn_inflated` (OccupancyGrid)

**Inflation rule (must match frozen spec)**:

- static inflation radius: `0.45m`
- dynamic inflation radius: `0.75m`
- merge: per-cell take `max(cost_static_inflated, cost_dyn_inflated, raw_static_lethal, dyn_block_local)` as appropriate

### Node B: `ydm_frontier_explorer` (new)

**Goal**: cluster frontiers, generate stance goals, score them (cheap + refined), plan a Theta\* path, and publish the selected target + plan; maintain stability state; trigger replans.

Recommended package location:

- Option 1 (minimal new package): add to `ros_ws/src/ydm_octomap_bridge` as a new executable.
- Option 2 (cleaner): create new package `ros_ws/src/ydm_exploration_planner`.

This plan assumes **Option 1** unless you explicitly want a new package.

**Subscriptions**:

- `/ydm/global_costmap_inflated` (or `/ydm/global_costmap` until inflation is implemented)
- `/ydm/global_static` (for unknown detection, if needed)
- `/ydm/global_dyn` (for risk integrals, if not included elsewhere)
- TF (`map<-base_link`) for robot pose in global grid
- Local planner feedback:
  - If using move_base+TEB: subscribe to relevant feedback or expose a simple `/ydm/teb_fail_count` topic

**Publications**:

- `/ydm/frontier_points` (MarkerArray)
- `/ydm/frontier_clusters` (MarkerArray: cluster polygons/centroids/text)
- `/ydm/selected_goal` (geometry_msgs/PoseStamped)
- `/ydm/global_plan` (nav_msgs/Path) **(the plan we score and also give to local planner)**
- Debug scalars:
  - `/ydm/selected_cluster_id` (std_msgs/Int32)
  - `/ydm/cluster_scores` (custom or Marker text)

---

## 3) Implementation Plan (Exact Steps for Codex)

### Step 1 — Make `dynprob_grid_mapper` inflation-correct

Files to modify:

- `ros_ws/src/ydm_octomap_bridge/src/dynprob_grid_mapper.cpp`
- `ros_ws/src/ydm_octomap_bridge/launch/ydm_all_in_one.launch` (only to expose params; keep defaults)
- `ros_ws/src/ydm_octomap_bridge/CMakeLists.txt` (only if new files/classes are added)

Tasks:

1. Add parameters:
   - `r_inflation_static` (default `0.45`)
   - `r_inflation_dyn_extra` (default `0.30`)
   - `inflation_cost_lethal` (default `100`)
2. Implement inflation:
   - Use a 2D distance transform or BFS-based distance-to-obstacle for occupancy grids.
   - Compute two inflated cost layers:
     - static inflation around `p_occ >= p_occ_th`
     - dynamic inflation around `p_dyn >= dyn_block_th` (radius includes static + extra)
   - Merge into:
     - global inflated costmap (weak dynamic penalty still allowed; but inflated dyn contributes cost)
     - local inflated costmap (dynamic inflated zone is lethal)
3. Preserve existing topics so existing RViz configs don’t break.

Acceptance checks:

- `catkin_make -C ros_ws` builds
- RViz: inflated topics appear and show larger safety margins than raw maps.

### Step 2 — Implement `ydm_frontier_explorer` skeleton (I/O + state)

Files to add/modify (Option 1: inside `ydm_octomap_bridge`):

- `ros_ws/src/ydm_octomap_bridge/src/ydm_frontier_explorer.cpp` *(new)*
- `ros_ws/src/ydm_octomap_bridge/CMakeLists.txt` *(add executable)*
- `ros_ws/src/ydm_octomap_bridge/package.xml` *(add deps: `geometry_msgs`, `std_msgs` if used)*
- `ros_ws/src/ydm_octomap_bridge/launch/ydm_all_in_one.launch` *(add arg + node group; default off or on as desired)*

Tasks:

1. Subscribe to global inflated costmap.
2. TF lookup for robot pose (map->base_link).
3. Publish markers for:
   - all frontier points
   - cluster centroids
   - selected goal
4. Maintain stable `cluster_id` across frames:
   - Quantize centroid to grid cells.
   - Match to previous clusters by nearest centroid within a threshold (e.g., 1.0m) and/or bbox overlap.
   - Handle split/merge: allow multiple current clusters to match one previous; prefer max IoU / min distance.

Acceptance checks:

- Node runs without TF exceptions when launched via `ydm_all_in_one.launch`.
- Markers update each cycle; cluster IDs don’t thrash when robot is static.

### Step 3 — Frontier extraction + clustering

Tasks:

1. Convert OccupancyGrid to a lightweight grid accessor:
   - treat `-1` as unknown
   - treat `[0..free_th]` as free
   - treat `>= lethal_th` as occupied/lethal
2. Frontier detection:
   - `free(x,y)` and any 8-neighbor is unknown => frontier
3. Cluster frontiers with 8-connected flood-fill.
4. Filter clusters:
   - `size >= min_cluster_cells (15)`

Acceptance checks:

- In known open areas, few/no frontiers.
- At map boundary of observed space, frontiers appear and cluster into contiguous regions.

### Step 4 — Stance goal generation (annulus sampling)

Tasks:

1. For each cluster:
   - compute centroid (in grid, then world)
2. Sample candidate stance points:
   - annulus `0.6m..1.0m`, step `15°`
   - order: smaller radius first; prefer heading aligned with robot forward direction (use robot yaw)
3. Candidate validity checks:
   - inside map bounds
   - in free space (not lethal/unknown)
   - footprint placement: treat “inflated costmap lethal => reject”
   - dynamic: `max(P_dyn)` in goal neighborhood <= `0.65`
4. Select the first valid stance point; if none, cluster is invalid for this cycle.

Acceptance checks:

- Goals never land on unknown or lethal.
- Goals keep a visible offset from obstacles (inflation effect).

### Step 5 — Scoring (cheap + refined IG) and Theta\* planning

Tasks:

1. Cheap score for all valid clusters:
   - fast IG proxy: count unknown within `R_gain` (choose and expose param; recommended `R_gain=3.0m`)
   - distance proxy: Euclidean distance robot->goal
   - dynamic proxy: max/sum of `P_dyn` within a radius around goal
2. Select `Top-K=6`.
3. For each Top-K candidate:
   - Compute refined `IG_k` via 2D ray-casting within `r_IG=4.5m`:
     - cast rays in angular steps (e.g., 2°–5°); stop on occupied; count first-unknown hits
   - Run Theta\*:
     - primary hard constraints: `occupied` is blocked
     - unknown is allowed but must satisfy global unknown constraints
   - Convert the continuous path to sampled points (0.05–0.10m step) and compute:
     - `unk_ratio`, `max_unk_run`, optional `unk_total`
     - `R_dyn_path = ∫ P_dyn ds`
     - `C_path = L_path + lambda_dyn * R_dyn_path + lambda_unk * unk_penalty`
4. Utility:
   - `U = IG - C_path` (keep weights as frozen defaults; expose params but keep defaults locked)
5. Choose best `U`, publish:
   - `/ydm/selected_goal`
   - `/ydm/global_plan` (nav_msgs/Path)

Acceptance checks:

- Unknown constraints actually reject “cutting through large unknown”.
- Chosen goal shifts to safer clusters when dynamic risk rises.

### Step 6 — Stability + cooldown + replanning triggers

Tasks:

1. Maintain state machine:
   - current target cluster_id, goal pose, last plan, timestamps
   - lock timer (`6s`)
   - cooldown set for cluster_ids (`20s`)
2. Replanning:
   - 1Hz timer tick triggers evaluation, unless no new map data
   - event triggers:
     - path lethal coverage ratio > 5%
     - `R_dyn_path_new > 1.5 * old`
     - local planner failures `>=10`
     - target cluster status change (disappeared / reached / cooled down)
3. During lock:
   - do not switch clusters
   - allow recompute path for same goal (Theta\* again)

Acceptance checks:

- When robot is stationary and map stable, selected cluster_id does not change rapidly.
- When a dynamic obstacle crosses, replanning happens quickly but does not thrash at high frequency.

### Step 7 — Integrate with TEB (via move_base) (config-only step)

Goal: use TEB as the local planner while your global plan comes from `/ydm/global_plan`.

Two minimal integration options:

1. **Goal-only** (simplest):
   - `ydm_frontier_explorer` only publishes `/move_base_simple/goal`.
   - move_base keeps using its own global planner.
   - *(This violates “Theta\* is the global planner”, but is a good fallback for bringup.)*

2. **Use Theta\* plan + TEB** (preferred, but needs a thin bridge):
   - Publish goal to move_base action.
   - Also publish `/ydm/global_plan` for visualization and diagnostics.
   - Keep move_base global planner on (NavFn) initially; later replace with a custom global planner plugin if needed.

For costmaps, if you want move_base/TEB to consume your 2D inflated grids:

- Switch costmap plugins to `costmap_2d::StaticLayer` (map_topic = your grid topic) and disable `VoxelLayer` + inflation to avoid double-inflation.

Files:

- `ros_ws/src/ydm_move_base_demo/config/*` (add a TEB config and a “static layer from /ydm/*_costmap_inflated” config)
- `ros_ws/src/ydm_move_base_demo/launch/move_base_ydm_demo.launch` (set `base_local_planner` to `teb_local_planner/TebLocalPlannerROS`)

Acceptance checks:

- move_base uses TEB (logs show `TebLocalPlannerROS` loaded)
- Local costmap obstacles reflect your inflated grid topic

---

## 4) Commands (Build / Run / Debug)

Build:

- `catkin_make -C ros_ws`

Run (Gazebo full stack):

- `roslaunch ydm_octomap_bridge ydm_all_in_one.launch`

Debug topics:

- `rostopic echo -n 1 /ydm/global_costmap_inflated`
- `rostopic echo -n 1 /ydm/selected_goal`
- `rostopic echo -n 1 /ydm/global_plan`

---

## 5) Non-Goals (Explicitly Out of Scope for This Plan)

- Implementing a full `nav_core::BaseGlobalPlanner` plugin for move_base (can be a later phase).
- Rewriting octomap_server into a true semantic octree type (ColorOcTree is already used for visualization).
- Full incremental frontier maintenance (start with full recompute; optimize only if needed).

