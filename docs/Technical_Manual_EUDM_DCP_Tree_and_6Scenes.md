# ROS-Free EUDM Behavioral Planner Technical Manual: 5-Layer DCP-Tree Architecture & 19+3 Engineering Bug Fixes (v2.2)

> **Package Edition:** ROS-Free EUDM Behavioral Planner — 3-Language Full-Stack 6-Scene Suite (`C++17 Zero-Dep` + `Python Pure-NumPy` + `MATLAB 0-Toolbox`)  
> **Academic Reference:** W. Ding, L. Zhang, J. Chen, S. Shen, *"EPSILON: An Efficient Planning System for Automated Vehicles in Highly Interactive Environments"*, IEEE Transactions on Robotics (T-RO), 2021.  
> **Key Engineering Upgrade (v2.2):** Bit-exact 3-language numerical parity (`0.00000 m` trajectory drift across C++17, Python, and MATLAB) over **6 high-density interactive scenarios** (3 multi-lap 180 s ring tracks + 3 12-lane unsignalized intersections), featuring a **true non-holonomic Ackermann bicycle model** (hard-clamped steering angle, steering rate, and lateral acceleration), **crosswalk low-speed lane-change gating**, **exact circular-arc cubic Bezier intersection paths with curvature speed limits**, and **exact 4-axis 2D OBB SAT collision auditing**. Completely strips out the 482-file ROS 1 Melodic / Protobuf / OOQP / gfortran / OpenCV dependency chain and resolves **19 hidden legacy defects + 3 endurance/kinematic pitfalls** for **0 collisions** across all 18 closed-loop runs and 300 s endurance stress tests.

---

## 1. Core EUDM Theory & 5-Layer DCP-Tree Architecture

Unlike single-step static policy evaluators (such as basic MPDM), **EUDM (Efficient Uncertainty-aware Decision Making)** uses a **Domain-Specific Closed-Loop Policy Tree (DCP-Tree)** to compose multi-stage longitudinal and lateral maneuvers over a 5-second horizon. Combined with **cooperative multi-agent forward simulation**, **mathematically provable bidirectional RSS safety envelopes**, and **MOBIL social courtesy cost**, EUDM delivers human-like tactical negotiation without combinatorial explosion.

### 1.1 5-Layer DCP-Tree Semantic Action Space (Horizon = 5.0 s)

The planning horizon is divided into 5 layers (`layer_time = 1.0 s`). To prevent lateral chattering and guarantee temporal continuity, Layer 0 carries over the remaining execution duration $t_0 \in [0.2, 1.0]\text{ s}$ of the previous cycle's `ongoing_action`:

* **Multi-Stage Lateral Semantics:**
  * **Lane Keeping:** `K-K-K-K-K`
  * **Immediate Lane Change:** `L-L-L-L-L` / `R-R-R-R-R` (latches a single target lane and automatically truncates to `K` upon reaching the target centerline, preventing illegal double-lane drift)
  * **Delayed Lane Change (`Delayed-LC`):** `K-L-L-L-L`, `K-K-L-L-L`, `K-R-R-R-R`, `K-K-R-R-R` — lets Ego cruise or yield in its current lane for 1–2 s while a fast adjacent vehicle passes, then seamlessly weave into the opening gap.
  * **Mid-Maneuver Abort (`Cancel-LC`):** When `ongoing` is `L` or `R`, automatically spawns `L-K-K-K-K`, `L-L-K-K-K` (or `R-K-K-K-K`), allowing Ego to abort safely back to its origin lane if an adjacent car suddenly cuts in or a high-speed pursuer closes from behind.
* **Multi-Stage Longitudinal Semantics (Layer-wise Decoupled):**
  * Maintain cruise (`M-M-M-M-M`), accelerate/overtake (`A-A-A-A-A`), defensive decelerate (`D-D-D-D-D`), and yield/stop (`S-S-S-S-S`).
  * **Staged Yield-Then-Commit:** `D-D-A-A-A` (ring gap-threading or intersection yield-to-lead-then-accelerate) and `S-S-D-M-A` (smooth full stop at crosswalk followed by gentle re-launch).

### 1.2 Corrected Bidirectional RSS Safety Envelope (Responsibility-Sensitive Safety)

For a rear vehicle speed $v_r \ge 0$ and front vehicle speed $v_f \ge 0$, using **strictly positive** minimum/maximum braking magnitudes ($a_{\text{brake,min}} > 0, \; a_{\text{brake,max}} > 0$):

$$d_{\min}^{\text{lon}}(v_r, v_f) = \max\!\left(d_{\text{static}},\; v_r \rho + \frac{1}{2} a_{\text{acc,max}} \rho^2 + \frac{(v_r + \rho a_{\text{acc,max}})^2}{2 a_{\text{brake,min}}} - \frac{v_f^2}{2 a_{\text{brake,max}}}\right)$$

* **Asymmetric Bidirectional Roles:** When Ego follows a lead vehicle, `RSS_STRICT_AS_REAR` applies; when Ego merges ahead of a target-lane rear vehicle, `RSS_STRICT_AS_FRONT` applies.
* **Zero-Relative-Speed Side-by-Side Guard:** Whenever bumper-to-bumper longitudinal clearance is `< side_margin` (`2.0–2.2 m`), `SideBySide` is triggered regardless of relative velocity, forbidding lane changes into an adjacent vehicle traveling at matching speed.
* **Virtual Barrier Evasion:** If a target-lane rear vehicle triggers `TooSlow` during a lane change, Ego activates a lateral virtual barrier to hold off crossing the lane divider; if Ego has already crossed and the road ahead is clear, Ego accelerates out of the hazard envelope.

### 1.3 MOBIL Social Courtesy & Discounted Multi-Objective Cost

Across the 5 rollout layers, total policy cost accumulates with discount factor $\gamma = 0.9^{k}$:

$$J(\pi) = \sum_{k=0}^{4} 0.9^k \Big( J_{\text{eff}}^{(k)} + J_{\text{RSS}}^{(k)} + J_{\text{comfort}}^{(k)} + J_{\text{MOBIL}}^{(k)} + J_{\text{nav}}^{(k)} \Big)$$

The **MOBIL** lane-change courtesy incentive is strictly evaluated as:

$$\Delta a_{\text{MOBIL}} = (\tilde{a}_c - a_c) + p \Big[(\tilde{a}_n - a_n) + (\tilde{a}_o - a_o)\Big]$$

where $c$ is Ego, $n$ is the new (target-lane) follower, $o$ is the old (origin-lane) follower, tildes denote post-lane-change IDM accelerations, and politeness factor $p = 0.35$.

### 1.4 True Non-Holonomic Ackermann Bicycle Model & Physical Consistency (v2.2)

Standard first-order lateral PD trackers with algebraic slip angles ($\psi = \psi_{\text{road}} - \operatorname{atan2}(v_r, v_s)$) produce severe **heading jumps (`> 700 deg/s`) and low-speed crabbing** during low-speed lane-change aborts. Version 2.2 replaces algebraic tracking on both the planner rollout and closed-loop simulator with a **true non-holonomic Ackermann kinematic bicycle model + Pure Pursuit steering limiter**:

$$\delta_{\text{raw}} = \arctan\!\left(L \cdot \frac{2 y_{\text{la}}}{L_d^2}\right), \quad |\delta| \le \min\!\left(\delta_{\max},\; \arctan\!\frac{L\,a_{\text{lat,max}}}{v^2}\right), \quad |\dot{\delta}| \le \dot{\delta}_{\max}$$

$$\dot{x} = v\cos\psi,\quad \dot{y} = v\sin\psi,\quad \dot{\psi} = \frac{v}{L}\tan\delta,\quad a_{\text{lat}} = v\dot{\psi} = \frac{v^2}{L}\tan\delta$$

* **Passenger-Car Physical Limits:** Wheelbase $L = 2.80\text{ m}$, max front steering angle $\delta_{\max} = 24.1^\circ$, max steering rate $\dot{\delta}_{\max} = 31.5^\circ/\text{s}$, lateral acceleration cap $a_{\text{lat,max}} = 2.60\text{ m/s}^2$, speed-adaptive lookahead $L_d = \operatorname{clamp}(0.90v + 6.5,\,6.5,\,22.0)\text{ m}$.
* **Mathematical Low-Speed Self-Lock:** As $v \to 0$, $\dot{\psi} \to 0$, mathematically preventing stationary heading twitching or lateral crabbing.
* **Crosswalk Low-Speed Lane-Change Gate (`PED_GATE`):** Suppresses nervous lane changes while yielding within $[-2\text{ m}, 28\text{ m}]$ upstream of a crosswalk at $v < 5.5\text{ m/s}$.
* **Exact 90-Degree Circular-Arc Cubic Bezier + Curvature Speed Limit:** Uses exact circular-arc Bezier handle length $0.3905 \cdot d = 0.5523 R$ paired with lookahead curvature speed limit $v_{\text{curve}} = \sqrt{2.35 / \kappa_{\max}}$, keeping max yaw rate `<= 24.0 deg/s` and max lateral acceleration `<= 2.69 m/s^2` across all 6 scenarios.

### 1.5 Exact 4-Axis 2D OBB SAT Clearance Kernel

Rough AABB and circle approximations are completely eliminated. Both the planner's `StrictSafetyCheck` (with dynamic safety inflation) and the simulator's ground-truth collision auditor (`MinGap <= 0` flags a collision) use right-handed counter-clockwise (CCW) headings (`yaw = 0` along `+X`) with exact 4-axis Separating Axis Theorem (SAT) + vertex-to-edge Euclidean distance. Every run automatically audits `MaxYr (deg/s)`, `MaxAy (m/s^2)`, and `MaxHd (deg)`.

---

## 2. Audit & Root-Cause Fixes of 19+3 Legacy EUDM Engineering Defects

Line-by-line auditing of legacy C++ `EUDM_v04`, legacy MATLAB `behavior_planner_v16`, and early Python ports uncovered and permanently fixed **19 legacy bugs + 3 endurance/kinematic flaws**:

### A. Legacy C++ `EUDM_v04` (9 Fixes: `C-E1` – `C-E9`)

| ID | Defect | Legacy Root Cause | v2.2 Engineering Fix |
| :--- | :--- | :--- | :--- |
| **C-E1** | S2 static roadblock drives away | `scenario_runner.cc` hardcoded `if (vid == 120) continue;`, leaving S2 static obstacle `#108` unfrozen | Explicit `is_static` flag locks all breakdown/work-zone vehicles (`#120/#108/#130`) strictly stationary |
| **C-E2** | Fake 10-lap spiral & premature exit | Stacked 10 identical loops and terminated at `cumulative_s > 600 m` (<1 full 653 m lap) | True periodic ring modulo $2\pi$; runs 180 s (`3.50–3.68` full laps) and supports `--max-time 300` (`5.62–6.41` laps) |
| **C-E3** | Forced `v >= 0.5 m/s` slow-speed crash | `std::max(target.velocity, 0.5)` prevented full stops, forcing slow rear-end impacts with static obstacles/pedestrians | Removed `0.5 m/s` floor; supports smooth full stop to `0.00 m/s` and clean re-acceleration |
| **C-E4** | Blind NPCs, in-place mutation, IDM div-by-zero | NPCs ignored Ego, updated in-place mid-loop, subtracted 4.8 m from center distance, and allowed `s_alpha <= 0` producing `NaN` | Double-buffered synchronous snapshot updates + NPC awareness of Ego/static cars/pedestrians + `s_alpha = max(0.35, gap)` clamp |
| **C-E5** | Ghost obstacle from exited intersection NPCs | Checked `dist_to_center < 15 m` without checking approach vs. departure, causing phantom emergency brakes | Explicitly clears conflicts once `ag.s > sn_out + L/2 + 2.2 m` |
| **C-E6** | Cross-traffic hard-projected to Ego lane + `R=6 m` circle | Assigned all crossing vehicles to `ego_lane` and used a single crude conflict circle | 12-lane chamfered cubic Bezier paths with exact precomputed pairwise conflict intervals `(se_in, se_out, sn_in, sn_out)` |
| **C-E7** | Missing intersection collision audit & teleportation | Zero collision checks, hardcoded `gap=50 m` allowing same-lane overlap, NPCs vanished `<3 m` from exit | Per-frame exact 2D OBB SAT audit + real same-lane IDM car-following + extended smooth exit rails |
| **C-E8** | Four subtle core planner bugs | (1) `floor(v)` truncation reading only `action_seq[1].lon`; (2) fixed `t=0` lane for cross-layer RSS; (3) misapplied `as_rear` on rear evasion; (4) spawning 30+ raw threads per tick | (1) Layer-wise floating-point IDM; (2) dynamic target-lane Frenet RSS; (3) strict `as_front/as_rear` split; (4) single cached multi-agent pre-rollout delivering ~12x speedup (`~0.4–1.0 ms/step`) |
| **C-E9** | 482-file ROS 1 / 9-library x86_64 lock-in | Hard-bound to ROS 1 Melodic, Protobuf, Eigen, OpenCV, glog, yaml-cpp, python3-dev, gfortran, BLAS/LAPACK, prebuilt OOQP `.a` | Clean-room **Pure C++17 STL zero-dependency** build compiling warning-free on Linux, macOS, Windows, and ARM64 |

### B. Legacy MATLAB `behavior_planner_v16` (7 Fixes: `M-E1` – `M-E7`)

| ID | Defect | Legacy Root Cause | v2.2 Engineering Fix |
| :--- | :--- | :--- | :--- |
| **M-E1** | **Inverted RSS sign (100% disabled safety)** | Negative `lon_brake_min = -3.0` yielded `min_dist ~ -34.4 m`, making `dist < min_dist` always false | All braking parameters strictly positive; RSS distance guaranteed `>= min_static_gap` |
| **M-E2** | Lane-blind RSS & missed side-by-side cars | Mixed all lanes longitudinally; lane-change guard only fired when `rel_v > 0.1`, clearing zero-relative-speed adjacent cars | Strict dynamic-lane lateral filtering + zero-relative-speed `SideBySide` block |
| **M-E3** | Double-lane drift on consecutive `LCL`/`LCR` | Recomputed target lane from live `cur_lane` every tick, drifting past the intended lane upon crossing the divider | Latches a single target lane per DCP sequence and transitions to `K` via `lc_finished` |
| **M-E4** | **Unused transposed trajectories & swapped MOBIL** | Transposed `obsForCost` was ignored in favor of untransposed `obsLayerTrajs`; `acc_o` and `acc_o_tilda` were swapped | Structured synchronous snapshot evaluation + corrected MOBIL `acc_o / acc_o_tilda` signs |
| **M-E5** | Inverted OBB rotation matrix & crude AABB | Clockwise kinematic heading paired with counter-clockwise OBB rotation tilted hulls backward | Unified CCW heading convention + exact 2D OBB SAT kernel |
| **M-E6** | Constant-speed fallback crash & Parallel Toolbox lock | All-infeasible fallback kept constant speed into obstacles; random respawns stacked cars; required Parallel Computing Toolbox | Built-in AEB safe fallback + periodic loop + **0 paid toolboxes** verified via `requiredFilesAndProducts` |
| **M-E7** | Single toy straight-road scenario | Lacked multi-lap rings, pedestrians, and unsignalized intersections | Full parity across all **6 high-density scenarios** (3 rings + 3 intersections) |

### C. Python Parity, Multi-Lap Endurance & Kinematic Fixes (`P-E1` – `P-E3`, `L-E1` – `L-E3`)

| ID | Defect | Root Cause | v2.2 Engineering Fix |
| :--- | :--- | :--- | :--- |
| **P-E1** | Incomplete Python scenarios | Only 2 toy scenarios without multi-lap rings, pedestrians, multi-car intersections, or MOBIL | 100% bit-exact alignment with C++17 & MATLAB across all 6 scenarios |
| **P-E2** | Crude Python collision model | AABB/radius checks without exact OBB SAT or multi-stage delayed/abort lane changes | Full 5-layer DCP-Tree + bidirectional RSS + MOBIL + exact 2D OBB SAT |
| **P-E3** | Python consecutive lane-change drift | Same dynamic `cur_lane` jump bug | Unified target-lane latching and completion truncation |
| **L-E1** | **Multi-lap pedestrian-vehicle courtesy deadlock** | Yielding stopped car and crosswalk pedestrian waited on each other indefinitely during 300 s runs | Pedestrians only yield to moving cars (cross immediately once car stops) + instant clearance once off-lane |
| **L-E2** | **Static-car "VIP empty lane" clearing artifact** | NPCs never returned to their original lane after bypassing a static hazard, emptying an entire lane for Ego | Added `home_lane` safe return after bypass + relaxed mid-range rear RSS pruning to elicit rich `Delayed-LC`, `Cancel-LC`, and `Virtual Barrier` maneuvers |
| **L-E3** | **Low-speed non-holonomic distortion & corner overload** | First-order lateral PD + algebraic slip caused `719.5 deg/s` yaw spikes during low-speed `Cancel-LC`; oversized Bezier arms drove `5.28 m/s^2` cornering | Replaced with true Ackermann bicycle kinematics + Pure Pursuit hard clamps + `PED_GATE` + exact circular-arc Bezier curvature speed cap — cutting max yaw rate by **97%** (`<= 24.0 deg/s`) and lateral acc to `<= 2.69 m/s^2` |

---

## 3. Unified 6 High-Complexity Scenarios (3 Multi-Lap Rings + 3 Intersections)

| Scene | Scenario Name | Traffic Composition & Challenges | Default Horizon | Demonstrated EUDM Capabilities & Audited Metrics |
| :---: | :--- | :--- | :---: | :--- |
| **S1** | Ring 3-Lane Balanced Dense Weaving + Static `#120` + Ped | 16 dynamic cars (balanced 3-lane flow with `home_lane` return) + static `#120` + crosswalk pedestrian `#121` (18 agents) | **180 s** (`3.68 laps`) | 11 smooth Ackermann LCs, 114 delayed-LC steps, 52 clean aborts; `MinGap=1.14 m`, `MaxYr=17.7 deg/s`, `MaxAy=2.67 m/s^2` |
| **S2** | Ring Dual-Lane Rolling Roadblocks + 18 m/s Surgers + 2 Peds | 18 dynamic cars including **3 dual-lane rolling slow-truck walls** + 18 m/s fast surgers + static `#108` + 2 pedestrians (21 agents) | **180 s** (`3.50 laps`) | 11 LCs, 124 delayed-LC steps, 40 aborts, smooth `0.00 m/s` crosswalk stop & re-launch; `MinGap=1.17 m`, `MaxYr=18.1 deg/s` |
| **S3** | Ring Ego-Tracking Cut-Ins + 21 m/s Pursuers + Constr `#130` | 16 dynamic cars including **3 Ego-tracking cut-in vehicles** + dual 21 m/s pursuers + 6 m work-zone truck `#130` + worker (18 agents) | **180 s** (`3.53 laps`) | **15 high-frequency LCs (28 LCs in 300 s)**, 169 delayed-LC steps, 50 clean `Cancel-LC` aborts; `MinGap=1.04 m`, `MaxYr=17.0 deg/s` |
| **S4** | Intersection Unprotected Left Turn vs 3-Car Platoon | Ego executes South-to-West circular-arc left turn against North-to-South 3-car staggered platoon + East-to-North right turner (5 vehicles) | `17.7 s` (goal) | Multi-stage `D-D-A` yield-then-thread + curvature speed cap; `MinGap=3.37 m`, `MaxYr=24.0 deg/s`, `MaxAy=2.35 m/s^2` |
| **S5** | Intersection 6-Car Bidirectional Cross-Straight Platoons | Ego drives South-to-North across West-to-East 3-car platoon (with truck) + East-to-West 2-car platoon + North-to-East left turner (7 vehicles) | `27.5 s` (goal) | Real NPC IDM car-following + 3 exact pairwise conflict zones; `MinGap=4.78 m`, `MaxYr=0.0 deg/s` |
| **S6** | Intersection 6-Car Four-Way High-Density Joint Game | Ego turns South-to-West while 6 mixed vehicles enter simultaneously from North, South, East, and West (7 vehicles) | `26.4 s` (goal) | Full 5-layer cooperative DCP-Tree + curvature-capped smooth left turn; `MinGap=4.14 m`, `MaxYr=23.7 deg/s`, `MaxAy=2.30 m/s^2` |

---

## 4. Quick Parameter Tuning & Endurance Stress Testing

* **300 s Multi-Lap Endurance Stress Tests (5.62–6.41 full laps, 0 deadlocks, 0 collisions):**
  * **C++17:** `./build/eudm_sim --all --max-time 300`
  * **Python:** `python3 run_eudm_demo.py --mode record --all --max-time 300`
  * **MATLAB:** `run_all_6_scenarios(300)`
* **Key Tunable Parameters:**
  * **DCP-Tree horizon & discounting:** `tree_height = 5`, `layer_time = 1.0 s`, `discount = 0.90`
  * **RSS aggressiveness vs. conservatism:** `response_time = 0.20–0.25 s`, `lon_brake_min = 3.0–3.2 m/s^2`, `lon_brake_max = 5.8–6.0 m/s^2`
  * **MOBIL courtesy factor:** `politeness = 0.35` (increase to yield more generously to target-lane rear traffic; decrease for more assertive gap-taking)
