# LuckRobot `v1.0-paper` Reproducibility & Deployment-Status Matrix

This release archives all reproducible simulation harnesses, deterministic benchmark logs, and a transparent deployment-status breakdown for our *Autonomous Robots* manuscript:

> **LuckRobot: Language-Guided Semantic Navigation with Active Disambiguation and Physically Decoupled Safe Autonomy for Domestic Service Robots**

## 1. Transparent Module Deployment Status

| Module / Experiment | Status in Public Repos | Evidence Type in Manuscript | Repository / Artifact |
|---|---|---|---|
| Dual-Orin Hardware & Camera–LiDAR Joint Calibration | **Physical Hardware Deployed** | Physical Prototype (Table 2, Suite 1; 3.481 mm RMS) | `luckrobot_v2` |
| HS-ALOF 2.5D Cross-Layer Costmap Retention | **Physical Hardware Deployed** + Simulation Ablation | Physical 322.1 s (Table 2, Suite 2) + `EXP-1` / `EXP-1B` | `luckrobot_v2` + `benchmarks/exp1_hsalof.py` |
| DDSM115 RS485 Bus & Loaded Step-Response Tuning | **Physical Hardware Deployed** | Physical 829 samples / 9.5 kg (Table 2, Suite 3) | `luckrobot_v2` |
| 50 Hz Wheel+IMU EKF + SLAM Toolbox Corridor Tracking | **Physical Hardware Deployed** | Physical >1,310 s indoor runs (Table 2, Suite 4) | `luckrobot_v2` |
| LIT-Explore Anti-Premature-Termination Exploration | **Physical Field Tested** + Multi-Apartment Benchmark | Physical 16/17 goals (Table 2, Suite 5) + `EXP-2` | `luckrobot_v2` + `benchmarks/exp2_lit_explore.py` |
| cuVSLAM Covariance-Gated Shadow Safeguard | **Physical Hardware Deployed** | Physical 535 s / 2,728 fault frames (Table 2, Suite 6) | `luckrobot_v2` |
| Edge Speech Front-End, Streaming TTS, ToolBatch | **Physical Hardware Deployed** + Concurrency Bench | Physical timing (Table 2, Suite 7) + `EXP-5` | `luckrobot_v2_ai` + `benchmarks/exp5_cerebrum_bench.py` |
| KAST-Map Vertex Anchoring, Active Disambiguation (`EXP-4/4B/4C`) & LOS Docking | **Simulation Benchmark Validated** *(base `luckrobot_v2_ai/tool_router.py` retains a mock ROS 2 navigation stub pending live end-to-end semantic nav integration)* | Controlled multi-apartment benchmarks (`EXP-4`, `4B`, `4C`) | `benchmarks/exp4_kast_map.py` + `results/exp4_kast_map_logs.json` |
| VP-DBSF Delay-Aware Braking Filter (`EXP-3`, `EXP-6D`) | **Simulation Benchmark Validated** *(physical floor $a_{\text{eff}}$ stop trials planned as next campaign)* | Controlled latency sweeps (`EXP-3`, `EXP-6D`) | `benchmarks/exp3_topp_cbf.py`, `benchmarks/exp6_stress_e2e.py` |
| Multi-Stage Reliability Sensitivity (`EXP-6A`) | **Analytical Monte Carlo Model** | Stage-compounding sensitivity (`EXP-6A`) | `benchmarks/exp6_stress_e2e.py` |

## 2. One-Command Reproduction of All Tables (`EXP-1` through `EXP-6D`)

```bash
pip install numpy scipy
python benchmarks/exp1_hsalof.py
python benchmarks/exp2_lit_explore.py
python benchmarks/exp3_topp_cbf.py
python benchmarks/exp4_kast_map.py
python benchmarks/exp5_cerebrum_bench.py
python benchmarks/exp6_stress_e2e.py
python benchmarks/print_verified_tables.py
```

All pre-computed deterministic outputs (including the 400-query audit log `results/exp4_kast_map_logs.json` and 500-query `EXP-4C` results in `results/exp4_kast_map.json`) are archived in `results/` with checksums verified in `SHA256SUMS.txt`.
