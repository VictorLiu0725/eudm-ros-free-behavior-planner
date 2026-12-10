# ROS-Free EUDM Behavioral Planner — 5-Layer DCP-Tree (C++17 + Python + MATLAB, 6 Scenes)

[![Full 3-Lang Source on Gumroad](https://img.shields.io/badge/Gumroad-Full%203--Lang%20Source%20%2439%20Launch-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang)
[![Free ROS 2 Debug Skill](https://img.shields.io/badge/Free%20%240%2B-ROS%202%20Autonomy%20Debug%20Skill-22C55E?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **Showcase & Benchmark Repository:** This public repository provides the live multi-scene demonstration media, 6-scenario closed-loop benchmarks, and complete technical manual (including 19+3 legacy EUDM bug fixes). Full **zero-dependency C++17 STL + Pure-NumPy Python + 0-Toolbox MATLAB** source code is available on [Gumroad (Launch price: $39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang).

![ROS-Free EUDM 6-Scene Live Demo](docs/media/eudm_demo.gif)

---

> 🇨🇳 **国内用户便捷获取（B站实机演示 & 小店微信/支付宝）**：观看 **[B站 1080p 实机演示视频](https://www.bilibili.com/video/BV177CJzyEVZ/)**，或直接前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。

## Escaping ROS 1 Melodic Dependency Hell for HKUST EPSILON / EUDM

Upstream HKUST EPSILON / EUDM spans 482 files locked to end-of-life ROS 1 Melodic / Ubuntu 18.04 (Protobuf, prebuilt x86_64 OOQP `.a` blobs, `gfortran`, BLAS/LAPACK, `yaml-cpp`, `glog`, OpenCV).

This clean-room **5-Layer Domain-Specific Closed-Loop Policy Tree (DCP-Tree)** implementation compiles in **< 2 seconds** with **zero third-party C++ libraries** (`-O3 -Wall -Wextra`, 0 warnings) and achieves **`0.00000000 m` cross-language trajectory drift** across C++17, Pure-NumPy Python, and Base MATLAB (0 paid toolboxes).

---

## Verified 6-Scene Closed-Loop Benchmark (18/18 Runs + 300s Endurance · 0 Collisions)

| Scene | Scenario Description | Duration / Laps | Exact SAT OBB MinGap | Decisions (`LC / Delayed / Cancel`) | Max YawRate / `a_y` | C++17 Mean Step | Collisions |
|---|---|---|---:|---|---|---:|---:|
| **S1** | 3-Lane Balanced Dense Weaving + Static + Crosswalk Ped (18 agents) | `180 s` (`3.68 laps`) | **`1.14 m`** | `11 / 114 / 52` | `17.7°/s` · `2.67 m/s²` | **`0.474 ms`** | **0** |
| **S2** | Dual-Lane Rolling Roadblocks + 18 m/s Surgers + 2 Peds (21 agents) | `180 s` (`3.50 laps`) | **`1.17 m`** | `11 / 124 / 40` | `18.1°/s` · `2.69 m/s²` | **`0.477 ms`** | **0** |
| **S3** | 3 Ego-Tracking Cut-Ins + Dual 21 m/s Pursuers + Work-Zone (18 agents) | `180 s` (`3.53 laps`) | **`1.04 m`** | `15 / 169 / 50` | `17.0°/s` · `2.68 m/s²` | **`0.647 ms`** | **0** |
| **S4** | 12-Lane Unprotected Left Turn vs. 3-Car Platoon (5 veh) | `17.7 s` | **`3.37 m`** | Gap-yield -> Turn | `24.0°/s` · `2.35 m/s²` | **`0.711 ms`** | **0** |
| **S5** | 12-Lane Bidirectional Cross-Straight Platoons (7 veh) | `27.5 s` | **`4.78 m`** | Conflict-zone weave | `0.0°/s` · `0.00 m/s²` | **`0.903 ms`** | **0** |
| **S6** | 12-Lane Four-Way High-Density Joint Game (7 veh) | `26.4 s` | **`4.14 m`** | 4-way cooperative | `23.7°/s` · `2.30 m/s²` | **`1.084 ms`** | **0** |

- **300 s Multi-Lap Endurance:** **18.13 cumulative laps** across S1–S3 (`6.41 + 5.62 + 6.10 laps`), **66 lane changes**, **0 deadlocks**, **0 collisions**.

### All 6 Interactive Scenarios Overview

![EUDM 6 Scenes Overview](docs/media/03_6Scenes_Overview_EN.png)

- **Full Technical Manual (5-Layer DCP-Tree + 19+3 Bug Fixes):** [docs/Technical_Manual_EUDM_DCP_Tree_and_6Scenes.md](docs/Technical_Manual_EUDM_DCP_Tree_and_6Scenes.md)
- **Full 1080p MP4 Demo (64 s):** [docs/media/02_Demo_1080p_EUDM_3Lang_EN.mp4](docs/media/02_Demo_1080p_EUDM_3Lang_EN.mp4)

---

## Get the Complete 3-Language Source Package

👉 **[Download ROS-Free EUDM C++17 + Python + MATLAB Source ZIP (Launch price: $39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang)**

---

## Related Autonomous Driving & Robotics Tools

| Project | Highlights | Links |
|---|---|---|
| **PNC-Diag MCP (OSS + Pro)** | Offline ROS 2 `.mcap`/`.db3` root-cause diagnosis & CI KPI gates (`uvx pnc-diag-mcp`) | [GitHub OSS](https://github.com/VictorLiu0725/pnc-diag-mcp) · [Pro ($39)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
| **Autonomy Debug (Agent Skill)** | **FREE ($0+ PWYW)** — 73-file evidence-gated ROS 2 debugging workflow for AI coding agents | [Free Download ($0+)](https://gumroadalbert.gumroad.com/l/autonomy-debug) |
| **3D Spatiotemporal DP + AL-iLQR** | 5-State RK4 (`7.71e-10`), `<= 0.5 mm` stop-line accuracy (`-225x` vs CILQR), >200 Hz 3-Lang | [GitHub Showcase](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark) · [Source ($39)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang) |
| **GameCILQR C++17 (6 Scenes)** | Continuous game-theoretic planner, `0.074–0.101 ms/step`, 60/60 Monte-Carlo 0 collisions | [GitHub Showcase](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving) · [Source ($39)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17) |
| **AL-SQP NMPC (Drone + Vehicle)** | Zero-solver C++17 + Pure NumPy + 0-Toolbox MATLAB (`0.22–1.00 ms/step`) | [GitHub Showcase](https://github.com/VictorLiu0725/nmpc-al-sqp-quadrotor-vehicle) · [Source ($39)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang) |
| **ROS-Free EUDM Behavioral Planner** | EPSILON-style 5-Layer DCP-Tree, `0.47–1.08 ms/step` C++17 + Python + MATLAB, 6 scenes | [GitHub Showcase](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) · [Source ($39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang) |
| **Vehicle Dynamics MPC & Tube-MPC** | Zero-OSQP `2.2 us/step` C++17, `-81.5%` wet+crosswind RMS + 12 Progressive MPC Labs | [GitHub Showcase](https://github.com/VictorLiu0725/vehicle-dynamics-tube-mpc-cpp17) · [Source ($39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17) |
| **Anti-Carsickness Lattice Pro** | 3-tier 0-toolbox MATLAB multi-lane Lattice, `-61.6%` mean motion sickness at 70 km/h | [GitHub Showcase](https://github.com/VictorLiu0725/anti-carsickness-lattice-planner) · [Source ($34)](https://gumroadalbert.gumroad.com/l/anti-carsickness-lattice) |
| **Apollo EM Planner + Eigen3 FEM** | Standalone SL+ST closed-loop + `0.29 ms` Zero-OSQP Eigen3 FEM smoother (`-89.8%` peak `\|kappa\|`) | [GitHub Showcase](https://github.com/VictorLiu0725/apollo-em-planner-eigen-fem) · [Source ($34)](https://gumroadalbert.gumroad.com/l/apollo-em-planner-fem) |

> 🇨🇳 **国内用户便捷获取（B站实机演示 & 小店微信/支付宝）**：观看 **[B站 1080p 实机演示视频](https://www.bilibili.com/video/BV177CJzyEVZ/)**，或直接前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
