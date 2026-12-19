# Bayesian EUDM v2.0 Behavioral Planner — DCP-Tree + Multi-Corridor CFB (C++17 + Python + MATLAB, 6 Scenes)

[![Full 3-Lang v2.0 Source on Gumroad](https://img.shields.io/badge/Gumroad-3--Lang%20v2.0%20Source%20%2439%20Launch-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang)
[![Zero ROS 1](https://img.shields.io/badge/C%2B%2B17%204T-0.53--1.88%20ms%2Fstep-00599C?style=for-the-badge&logo=cplusplus)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang)
[![Bit-Exact Parity](https://img.shields.io/badge/3--Lang%20Parity-0.000000%20m%20Drift-10b981?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang)
[![Free ROS 2 Debug Skill](https://img.shields.io/badge/Free%20%240%2B-ROS%202%20Autonomy%20Debug%20Skill-22C55E?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **v2.0 Major Upgrade (Showcase & Benchmark Repository):** Upgraded from deterministic EUDM to full **Bayesian EUDM (Single-Switch 5-Layer DCP-Tree + Multi-Corridor Conditional Focused Branching over up to 8 Joint Intent Worlds)** with **`0.000000 m` cross-language trajectory parity (6,038 frames, 2,578 multi-world frames)** across **Pure C++17 STL**, **Pure-NumPy Python**, and **Base MATLAB (0 paid toolboxes)**. Full buildable source is available on [Gumroad (Launch price: `$39`)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang).

<p align="center">
  <img src="docs/media/eudm_demo.gif" alt="Bayesian EUDM v2.0 6-Scene Live Demo" width="900" />
</p>

---

> 🇨🇳 **国内用户便捷获取（B站实机演示 & 小店微信/支付宝）**：观看 **[B站 1080p 实机演示视频](https://www.bilibili.com/video/BV177CJzyEVZ/)**，或直接前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。

## Both Pillars of EUDM (DCP-Tree + Multi-Corridor CFB) Without ROS 1 Melodic Hell

Upstream HKUST EPSILON / EUDM spans 482 files locked to end-of-life ROS 1 Melodic / Ubuntu 18.04 (Protobuf, prebuilt OOQP `.a` blobs, `gfortran`, BLAS/LAPACK, `yaml-cpp`, `glog`, OpenCV), while most simplified rewrites drop **Conditional Focused Branching (CFB)** completely.

**Bayesian EUDM v2.0** delivers both pillars with **zero third-party C++ libraries** (deterministic 4-thread `ThreadPool`, bit-exact `1T == 4T`, **`0.53–1.88 ms/step`**) and **`0.000000 m` parity** across C++17, Pure-NumPy Python, and 0-Toolbox MATLAB:

- **3-State Ring Belief `{LK, LCL, LCR}` with Cross-Centerline Continuity:** Continuous signed radial displacement preserves cut-in belief smoothly across lane centerlines (`P(LCL) = 0.957` carried straight into CFB).
- **Residual-Deceleration Intersection Yield Belief + Non-Reversing Clamp:** Separates curve slowdown and car-following from genuine yielding (`a >= -v/dt`), eliminating intersection deadlocks.
- **Multi-Corridor CFB (`OccupiedLanesForScript`):** Audits surrounding cut-in threats across **both** current and target lanes during delayed/aborted lane changes, branching up to 3 uncertain critical agents (`2^3 = 8` joint intent worlds) while locking confident agents to MAP and tracking `screened_tail`.
- **Strict No-Shield Verification (`--strict-planner`) & Paper Table I Ablation:** Strips external emergency braking overrides, LC vetoes, and ground-truth `cutin` peeking — **36/36 nominal + strict runs** across 3 languages + **300 s C++17 strict endurance (18.0 laps)** pass with **0 collisions**. Built-in `--no-cfb` (EDM ablation) and `--obs-noise 0.5 / 1.0` calibration benchmarks pass `6/6` with **0 collisions** (ring Brier score **`0.0234`**, `11.32x` class separation at `noise = 1.0`).

---

## Verified v2.0 6-Scene Closed-Loop Benchmark (36/36 Nominal + Strict · 0 Collisions)

| Scene | Scenario Description | Multi-World Frames | Exact SAT OBB MinGap (Nominal / Strict) | C++17 4T Mean Step | Collisions |
|---|---|---:|---:|---:|---:|
| **S1** | 18-Agent Dense Weaving + Static `#120` + Crosswalk Ped (`3.73 laps`) | `754` | **`0.94 m` / `0.97 m`** | **`0.69 ms`** | **0** |
| **S2** | 21-Agent Rolling Roadblocks + 18 m/s Surgers + 2 Peds (`3.50 laps`) | `890` | **`1.15 m` / `1.15 m`** | **`0.79 ms`** | **0** |
| **S3** | 18-Agent 3× Tracking Cut-Ins + Dual 21 m/s Pursuers (`3.53 laps`) | `634` | **`1.64 m` / `1.64 m`** | **`0.77 ms`** | **0** |
| **S4** | 12-Lane Unprotected Left Turn vs. 5-Veh Platoon (`17.5 s`) | `46` | **`3.46 m` / `1.77 m`** | **`0.53 ms`** | **0** |
| **S5** | 12-Lane Bidirectional Cross-Straight (`7 veh`, `19.2 s`) | `114` | **`1.85 m` / `2.02 m`** | **`1.41 ms`** | **0** |
| **S6** | 12-Lane Four-Way Joint Game (`7 veh`, `26.5 s`) | `140` | **`3.42 m` / `1.67 m`** | **`1.88 ms`** | **0** |

- **300 s C++17 Strict Endurance:** **18.0 cumulative ring laps**, **0 deadlocks**, **0 collisions**.
- **Honest Capability Boundaries:** Unfocused agents use MAP intents and binary per-agent cut-in destinations; modeled risk is a conditional planning metric rather than an unconditional real-world safety guarantee or hard-RTOS certification.

### All 6 Interactive Scenarios Overview

<p align="center">
  <img src="docs/media/03_6Scenes_Overview_EN.png" alt="Bayesian EUDM v2.0 6 Scenes Overview" width="900" />
</p>

- **Full 1080p v2.0 MP4 Demo:** [docs/media/02_Demo_1080p_EUDM_3Lang_EN.mp4](docs/media/02_Demo_1080p_EUDM_3Lang_EN.mp4)
- **v1.0 DCP-Tree & 19+3 Legacy Bug-Fix Reference:** [docs/Technical_Manual_EUDM_DCP_Tree_and_6Scenes.md](docs/Technical_Manual_EUDM_DCP_Tree_and_6Scenes.md)

---

## Get the Complete 3-Language v2.0 Source Package

👉 **[Download Bayesian EUDM v2.0 C++17 + Python + MATLAB Source ZIP (Launch price: `$39`, Commercial Single-Seat License)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang)**

---

## Related Autonomous Driving & Robotics Tools

| Project | Highlights | Links |
|---|---|---|
| **Bayesian MPDM v4.6 (3-Lang, 6 Scenes)** | Windowed Bayesian intent + up to 16 joint worlds + 10s brake-stop + urban signals/peds, 156 stress runs 0 coll | [Source ($39)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang) |
| **Contingency AL-iLQGames v2.0 (C++17)** | Zero-Eigen coupled Feedback Nash + 0.5s shared-prefix contingency tree, `60/60` strict no-shield 0 coll | [GitHub Showcase](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving) · [Source ($39)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17) |
| **Belief-Space K-Level MCTS v2.0 (C++17)** | Zero-dep C++17 belief-space discrete game planner, `P_coll<=1%` + CVaR, 20 CTest gates, `60/60` strict 0 coll | [Source ($29)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17) |
| **PNC-Diag MCP (OSS + Pro)** | Offline ROS 2 `.mcap`/`.db3` root-cause diagnosis & CI KPI gates (`uvx pnc-diag-mcp`) | [GitHub OSS](https://github.com/VictorLiu0725/pnc-diag-mcp) · [Pro ($39)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
| **Autonomy Debug (Agent Skill)** | **FREE ($0+ PWYW)** — 73-file evidence-gated ROS 2 debugging workflow for AI coding agents | [Free Download ($0+)](https://gumroadalbert.gumroad.com/l/autonomy-debug) |
| **3D Spatiotemporal DP + AL-iLQR** | 5-State RK4 (`7.71e-10`), `<= 0.5 mm` stop-line accuracy (`-225x` vs CILQR), >200 Hz 3-Lang | [GitHub Showcase](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark) · [Source ($39)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang) |
| **AL-SQP NMPC (Drone + Vehicle)** | Zero-solver C++17 + Pure NumPy + 0-Toolbox MATLAB (`0.22–1.00 ms/step`) | [GitHub Showcase](https://github.com/VictorLiu0725/nmpc-al-sqp-quadrotor-vehicle) · [Source ($39)](https://gumroadalbert.gumroad.com/l/nmpc-al-sqp-3lang) |
| **Vehicle Dynamics MPC & Tube-MPC** | Zero-OSQP `2.2 us/step` C++17, `-81.5%` wet+crosswind RMS + 12 Progressive MPC Labs | [GitHub Showcase](https://github.com/VictorLiu0725/vehicle-dynamics-tube-mpc-cpp17) · [Source ($39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17) |
| **Anti-Carsickness Lattice Pro** | 3-tier 0-toolbox MATLAB multi-lane Lattice, `-61.6%` mean motion sickness at 70 km/h | [GitHub Showcase](https://github.com/VictorLiu0725/anti-carsickness-lattice-planner) · [Source ($34)](https://gumroadalbert.gumroad.com/l/anti-carsickness-lattice) |
| **Apollo EM Planner + Eigen3 FEM** | Standalone SL+ST closed-loop + `0.29 ms` Zero-OSQP Eigen3 FEM smoother (`-89.8%` peak `\|kappa\|`) | [GitHub Showcase](https://github.com/VictorLiu0725/apollo-em-planner-eigen-fem) · [Source ($34)](https://gumroadalbert.gumroad.com/l/apollo-em-planner-fem) |

> 🇨🇳 **国内用户便捷获取（B站实机演示 & 小店微信/支付宝）**：观看 **[B站 1080p 实机演示视频](https://www.bilibili.com/video/BV177CJzyEVZ/)**，或直接前往 **[B站小店](https://b23.tv/ffNI0de)** 获取对应中文版源码包与实机资料。
