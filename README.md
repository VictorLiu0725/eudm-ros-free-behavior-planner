# Bayesian EUDM v2.0 Behavioral Planner: DCP-Tree + Multi-Corridor CFB (C++17 + Python + MATLAB, 6 Scenes)

[![C++17 4T](https://img.shields.io/badge/C%2B%2B17%204T-0.53--1.88%20ms%2Fstep-00599C?style=for-the-badge&logo=cplusplus)](#verified-benchmarks)
[![Bit-Exact Parity](https://img.shields.io/badge/3--Lang%20Parity-0.000000%20m%20Drift-10b981?style=for-the-badge)](#verified-benchmarks)
[![Strict No-Shield](https://img.shields.io/badge/Strict%20No--Shield-36%2F36%20Zero%20Collisions-22c55e?style=for-the-badge)](#verified-benchmarks)
[![Source ZIP on Gumroad](https://img.shields.io/badge/Source%20ZIP-%2439%20on%20Gumroad-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang)

> **Architecture, Benchmark & Pre-Purchase Evaluation Repository:** Zero-ROS engineering implementation of **both pillars of HKUST's ICRA 2020 EUDM** — Single-Switch 5-Layer **DCP-Tree** and Multi-Corridor **Conditional Focused Branching (CFB)** over up to 8 joint intent worlds — with **`0.000000 m` cross-language trajectory parity (6,038 frames, 2,578 multi-world frames)** across **Pure C++17 STL**, **Python Pure-NumPy**, and **Base MATLAB (0 paid toolboxes)**.

<p align="center">
  <img src="docs/media/eudm_demo.gif" alt="Bayesian EUDM v2.0 6-Scene Live Demo" width="900" />
</p>

## Quick Evaluation Summary

| Item | Details |
|---|---|
| **Full 1080p 6-Scene Replay** | [Watch all 6 scenes on YouTube (1080p)](https://youtu.be/tUSw9QE9BKo) |
| **Technical Reference** | [v1.0 DCP-Tree & Legacy Bug-Fix Reference](docs/Technical_Manual_EUDM_DCP_Tree_and_6Scenes.md) · [Behavioral Planning Blog Series](https://victorliu0725.github.io/) |
| **Verified Performance** | `0.53–1.88 ms/step` (deterministic 4T C++17, bit-exact `1T == 4T`), **`0.000000 m` 3-lang parity**, **36/36 nominal + strict runs & 300 s endurance (18.0 laps) with 0 collisions** ([full table](#verified-benchmarks)) |
| **Runtime Environment** | Zero ROS 1, zero OOQP/Protobuf/OpenCV, zero third-party C++ libraries, zero paid MATLAB toolboxes ([exact requirements](#runtime-environment)) |
| **Delivery Package** | `Bayesian_EUDM_v2_0_CFB_MultiWorld_3Lang_6Scenes_EN.zip` — C++17 + Python + MATLAB full buildable source, CTest, `--strict-planner` / `--no-cfb` / `--obs-noise` ablation suite ([file layout](#whats-included)) |
| **License Scope** | Commercial Single-Seat License for individual R&D, internal prototyping, and benchmarking ([full terms](#license-scope)) |
| **Full Source Package** | **[Get Bayesian EUDM v2.0 Source ZIP on Gumroad (`$39` one-time, lifetime access)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang)** |

---

## Architecture Highlights (Both Pillars Without ROS 1 Melodic)

Upstream HKUST EPSILON / EUDM spans 482 files tied to end-of-life ROS 1 Melodic / Ubuntu 18.04 (Protobuf, prebuilt OOQP `.a` blobs, `gfortran`, BLAS/LAPACK, `yaml-cpp`, `glog`, OpenCV), while most simplified rewrites drop **Conditional Focused Branching (CFB)** altogether.

**Bayesian EUDM v2.0** implements both pillars with **zero third-party C++ libraries** (deterministic 4-thread `ThreadPool`, bit-exact `1T == 4T`, **`0.53–1.88 ms/step`**) and **`0.000000 m` parity** across C++17, Pure-NumPy Python, and 0-Toolbox MATLAB:

- **3-State Ring Belief `{LK, LCL, LCR}` with Cross-Centerline Continuity:** Continuous signed radial displacement carries cut-in belief smoothly across lane centerlines (`P(LCL) = 0.957` passed directly into CFB without collapsing to zero mid-merge).
- **Residual-Deceleration Intersection Yield Belief + Non-Reversing Clamp:** Separates curve slowdown and car-following from genuine yielding (`a >= -v/dt`), eliminating intersection deadlocks.
- **Multi-Corridor CFB (`OccupiedLanesForScript`):** Audits surrounding cut-in threats across **both** current and target lanes during delayed and aborted lane changes, branching up to 3 uncertain critical agents (`2^3 = 8` joint intent worlds) while locking confident agents to MAP and tracking `screened_tail`.
- **Strict No-Shield Verification (`--strict-planner`) & Paper Table I Ablation:** Strips external emergency braking overrides, LC vetoes, and ground-truth `cutin` peeking. All **36/36 nominal + strict runs** across 3 languages + **300 s C++17 strict endurance (18.0 laps)** complete with **0 collisions**. Built-in `--no-cfb` (EDM ablation) and `--obs-noise 0.5 / 1.0` calibration benchmarks pass `6/6` with **0 collisions** (ring Brier score **`0.0234`**, `11.32x` class separation at `noise = 1.0`).

---

## Verified Benchmarks

### 6-Scene Closed-Loop Benchmark (`36/36` Nominal + Strict · `0` Collisions)

| Scene | Scenario Description | Multi-World Frames | Exact SAT OBB MinGap (Nominal / Strict) | C++17 4T Mean Step | Collisions |
|---|---|---:|---:|---:|---:|
| **S1** | 18-Agent Dense Weaving + Static `#120` + Crosswalk Ped (`3.73 laps`) | `754` | **`0.94 m` / `0.97 m`** | **`0.69 ms`** | **0** |
| **S2** | 21-Agent Rolling Roadblocks + 18 m/s Surgers + 2 Peds (`3.50 laps`) | `890` | **`1.15 m` / `1.15 m`** | **`0.79 ms`** | **0** |
| **S3** | 18-Agent 3x Tracking Cut-Ins + Dual 21 m/s Pursuers (`3.53 laps`) | `634` | **`1.64 m` / `1.64 m`** | **`0.77 ms`** | **0** |
| **S4** | 12-Lane Unprotected Left Turn vs. 5-Veh Platoon (`17.5 s`) | `46` | **`3.46 m` / `1.77 m`** | **`0.53 ms`** | **0** |
| **S5** | 12-Lane Bidirectional Cross-Straight (`7 veh`, `19.2 s`) | `114` | **`1.85 m` / `2.02 m`** | **`1.41 ms`** | **0** |
| **S6** | 12-Lane Four-Way Joint Game (`7 veh`, `26.5 s`) | `140` | **`3.42 m` / `1.67 m`** | **`1.88 ms`** | **0** |

- **300 s C++17 Strict Endurance:** **18.0 cumulative ring laps**, **0 deadlocks**, **0 collisions**.
- **Cross-Language Parity:** **`0.000000 m`** max trajectory drift across `6,038` frames (`2,578` multi-world frames) in C++17, Python Pure-NumPy, and Base MATLAB.
- **Honest Capability Boundaries:** Unfocused agents use MAP intents and binary per-agent cut-in destinations; modeled risk is a conditional planning metric rather than an unconditional real-world safety guarantee or hard-RTOS certification.

<p align="center">
  <img src="docs/media/03_6Scenes_Overview_EN.png" alt="Bayesian EUDM v2.0 6 Scenes Overview" width="900" />
</p>

---

## Runtime Environment

| Language Port | Required Tools | Third-Party Dependencies | Tested OS |
|---|---|---|---|
| **C++17 Engine** | Any C++17 compiler (`g++` / `clang++` / `MSVC`) + `CMake >= 3.12` | **None** (zero ROS 1, zero OOQP/Protobuf/OpenCV) | Linux, macOS, Windows |
| **Python Engine & Replay** | `Python >= 3.9` | `numpy`, `matplotlib`, `Pillow` (`ffmpeg` optional for MP4 export; no SciPy or ROS) | Linux, macOS, Windows |
| **MATLAB Engine** | Base `MATLAB R2018b+` | **None** (0 paid toolboxes, audited via `requiredFilesAndProducts`) | Linux, macOS, Windows |

---

## What Is Included

This public repository holds the architecture overview, benchmark results, legacy manual, and demo media. The downloadable package **`Bayesian_EUDM_v2_0_CFB_MultiWorld_3Lang_6Scenes_EN.zip`** contains:

```text
Bayesian_EUDM_v2_0_CFB_MultiWorld_3Lang_6Scenes_EN.zip
├── README.md                          # Quick-start build & run commands for all 3 languages
├── BAYESIAN_EUDM_DESIGN_EN.md         # Full Bayesian intent & multi-corridor CFB design specification
├── 01_CPP17_EUDM_6Scenes/             # Pure C++17 STL source + deterministic 4T pool, CTest suite,
│                                      # --strict-planner / --no-cfb / --obs-noise flags, ./run_live.sh 4,
│                                      # and benchmark_eudm_paper_metrics.py (Paper Table I ablation)
├── 02_Python_EUDM_6Scenes/            # Pure-NumPy bit-exact port, live GUI, headless CSV recorder, unit tests
└── 03_MATLAB_EUDM_6Scenes/            # Base MATLAB port (0 toolboxes), Visualizer.m, test_bayesian_eudm.m
```

---

## License Scope

The source package is licensed under a **Commercial Single-Seat License** (one-time purchase, lifetime access, no subscription):

- **Allowed:** Study, modify, and integrate the code into your personal, academic, thesis, or single-engineer internal commercial R&D prototypes and closed-loop benchmarks.
- **Not Allowed:** Redistributing, reselling, sharing, or publishing the paid source code publicly (in whole or as a competing template/course package).
- **Direct Support:** Reply to your Gumroad receipt email for compile or environment setup help.

### Get the Full 3-Language v2.0 Source Package

**[Download Bayesian EUDM v2.0 Source ZIP on Gumroad (`$39` one-time purchase)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang)**

*Technical notes & behavioral planning blog series: [victorliu0725.github.io](https://victorliu0725.github.io/)*

---

<sub>中文用户参考：[B站 1080p 演示](https://www.bilibili.com/video/BV177CJzyEVZ/) · [B站小店](https://b23.tv/ffNI0de)</sub>
