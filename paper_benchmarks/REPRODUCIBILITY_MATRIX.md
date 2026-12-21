# LuckRobot `v1.1-paper` Reproducibility & Deployment-Status Matrix

This release (`v1.1-paper`) archives all cross-platform reproducible simulation harnesses (zero external dependencies beyond `numpy`), deterministic benchmark outputs, per-query disambiguation logs (`results/exp4_kast_map_logs.json`), real Jetson physical field-audit summaries (`results/exp7_physical_jetson_audit.json`, including the 16-bag / 6,582 s physical braking audit), and a transparent **Physical Hardware vs. Simulation vs. Pending Campaign** breakdown for our *Autonomous Robots* manuscript:

> **LuckRobot: Language-Guided Semantic Navigation with Active Disambiguation and Physically Decoupled Safe Autonomy for Domestic Service Robots**

## What Changed in `v1.1-paper` (Code–Math Consistency Upgrade)
1. **Fair Loop-Closure Ablation & Pure-NumPy Hungarian Solver (`exp2_lit_explore.py`)**: Removed artificial revisit-penalty biasing on `LIT-NoLoopReassoc`; implemented an exact $O(M^3)$ pure-NumPy Kuhn–Munkres solver directly evaluating Eq. (12) $W(i,j)=0.70\,\mathrm{IoU}+0.30\,\mathrm{Jaccard}(\mathrm{Portals})$ with Frontier-Presence Override (`100.0%` match accuracy, mean $W=0.85$, `1.551 ms`).
2. **Full 2D Mahalanobis DBSCAN, 4 Distinct Floorplans, Dijkstra Geodesic, & Calibrated $\gamma=4.5$ (`exp4_kast_map.py`)**: Replaced shared floorplans with 4 distinct apartments; implemented Eq. (3) range/bearing covariance Mahalanobis clustering ($\epsilon=0.02\text{ m}^2$, $\varepsilon_{\text{geo}}=3.0$, inverse-cov fusion), 8-neighbor Dijkstra geodesic $D_{\text{nav}}$ in Eq. (9)–(10), structured attribute-embedding matching, calibrated reply gain $\gamma=4.5$, and full 4-outcome R4 reporting (Correct / Wrong / Safe Abort / Unnecessary Abort) for both 1-round (`KAST-Full-1R`) and max-2-round (`KAST-Full-2R`) clarification.
3. **Unified Control Physics & Dual-Regime Theorem 1 Verification (`exp3_topp_cbf.py`, `exp6_stress_e2e.py`)**: Unified $R_{\text{robot}}=0.21\text{ m}$, $R_{\text{safe}}=0.22\text{ m}$, $\Delta t_{\text{cbf}}=0.05\text{ s}$, $a_{\max}=0.85\text{ m/s}^2$, $a_{\text{eff}}=0.72\text{ m/s}^2$ across `EXP-3` and `EXP-6D`, splitting `EXP-6D` explicitly into **In-Assumption Verification** (H1 & H3 satisfied in `180/180` trials) and **Out-of-Assumption Stress**.
4. **Trajectory-Level A\* 3D Swept-Footprint Verification (`exp1_hsalof.py`)**: Upgraded `EXP-1` safety from 6-cell sampling to 2D A\* trajectory planning + swept circular footprint 3D collision checking across 16 cross-overhang start–goal pairs per trial (reported alongside free-space map consistency).
5. **16-Bag Real Physical Braking Audit (`audit_physical_jetson_data.py`, `exp7_physical_jetson_audit.json`)**: Scanned all 16 real Oct 23–25, 2026 ROS 2 field bags (`6,582.1 s`, 22 stops $\ge 0.25\text{ m/s}$), confirming `0.656–0.871 m/s²` peak 200 ms motor deceleration during abrupt stops, `0.265–0.340 m/s²` end-to-end effective deceleration with velocity smoother, and 2 real Collision-Monitor zero-cut stops.

## 1. Transparent Module Deployment Status (Physical vs. Simulation vs. Pending)

| Module / Experiment | Status in Public Repos | Evidence Type in Manuscript | Repository / Artifact |
|---|---|---|---|
| Dual-Orin Hardware & Camera–LiDAR Joint Calibration | **Physical Hardware Deployed** | Physical Prototype (Table 2, Suite 1; `3.481 mm` RMS) | `luckrobot_v2` |
| HS-ALOF 2.5D Cross-Layer Costmap Retention | **Physical Hardware Deployed** + A\* 3D Trajectory Ablation | Physical `322.1 s` (Table 2, Suite 2; `99.94%` retention) + `EXP-1` / `EXP-1B` (`92.3%` 3D Traj Safe) | `luckrobot_v2` + `benchmarks/exp1_hsalof.py` |
| DDSM115 RS485 Bus, Ramp 50→10 & 16-Bag Braking Audit | **Physical Hardware Deployed** *(16 Oct 23–25 bags, `6,582.1 s`)* | Physical 829 bus samples + 22 stops $\ge 0.25\text{ m/s}$ (`0.656–0.871 m/s²` peak motor decel, `0.265–0.340 m/s²` e2e, 2 CM cuts; Table 2 Suites 3 & 9) | `luckrobot_v2` + `results/exp7_physical_jetson_audit.json` |
| 50 Hz Wheel+IMU EKF + SLAM Toolbox Corridor Tracking | **Physical Hardware Deployed** | Physical `>1,310 s` baseline runs (Table 2, Suite 4) | `luckrobot_v2` |
| LIT-Explore Anti-Premature-Termination Exploration | **Physical Field Tested** + Fair Multi-Apartment Benchmark | Physical `16/17` goals (Table 2, Suite 5) + `EXP-2` (`100.0%` $R_{95}$, `100.0%` DynRec) | `luckrobot_v2` + `benchmarks/exp2_lit_explore.py` |
| cuVSLAM Covariance-Gated Shadow Safeguard | **Physical Hardware Deployed** | Physical `535 s` / `2,728` fault frames rejected (Table 2, Suite 6) | `luckrobot_v2` |
| Edge Speech Front-End, Streaming TTS, ToolBatch | **Physical Hardware Deployed** + Concurrency Bench | Physical timing (Table 2, Suite 7) + `EXP-5` (`1.32–1.90×`, `−41.6%` TTFA) | `luckrobot_v2_ai` + `benchmarks/exp5_cerebrum_bench.py` |
| UDP 4 MiB Depth Fix, 54-Episode Indoor Nav (`0.40 m/s`) & `2,374 s` Jetson `tegrastats` | **Physical Hardware Deployed** *(Oct 24–25, 2026 ROS 2 bags)* | Physical 6 runs / `2,399.6 s` (`0/36,042` drops `>0.35 s`, `48/54` reached, `20/20` Run 4, `74.0–77.5%` CPU p50, `96.3%` peak; Table 2 Suites 8–9, Sec. 6.8, Fig. 11, Table 13) | `luckrobot_v2` + `results/exp7_physical_jetson_audit.json` |
| On-Jetson Passive RGB-D Semantic Perception Probe (`YOLO11s-seg` / `YOLOE-11s-seg`) & ROS 2 Bridge | **Physical Hardware Deployed** *(passive perception + Cerebellum supervisor/feedback; voice→wheel closed-loop bags pending)* | Physical Gemini 336L `0.019–0.020 ms` RGB-D sync, `84.6–87.3%` valid `<3 m`, `/robot/system/*` & `/robot/feedback/*` live (Table 2 Suite 10, Sec. 6.8, Fig. 11d) | `luckrobot_v2` + `results/exp7_physical_jetson_audit.json` |
| KAST-Map Vertex Anchoring, Active Disambiguation (`EXP-4/4B/4C`) & Dijkstra LOS Docking | **Simulation Benchmark Validated** *(base `luckrobot_v2_ai/tool_router.py` retains a mock ROS 2 navigation stub pending archived closed-loop logs)* | Controlled 4-floorplan benchmarks (`EXP-4` 355q + `4B` 150q + `4C` 500q = `1,005` queries; `2.11 MB` / `4.7 KB` JSON, `0.0%` wall fail, `0.0%` wrong dispatch) | `benchmarks/exp4_kast_map.py` + `results/exp4_kast_map_logs.json` |
| VP-DBSF Delay-Aware Braking Filter (`EXP-3`, `EXP-6D`) | **Simulation Benchmark Validated** *(paired with 16-bag real braking audit)* | Unified latency sweeps (`EXP-3`, `EXP-6D` In-Assumption `180/180` + Stress) | `benchmarks/exp3_topp_cbf.py`, `benchmarks/exp6_stress_e2e.py` |
| Multi-Stage Reliability Sensitivity (`EXP-6A`) | **Analytical Monte Carlo Model** | Stage-compounding sensitivity (`EXP-6A`: `96.5%` vs. `27.5%` HOV-SG+Voxel) | `benchmarks/exp6_stress_e2e.py` |
| Archived Closed-Loop Voice → KAST-Map → Nav2 Physical Trials (`EXP-7`) & Single-vs-Dual Orin Fault Injection (`EXP-8`) | **Pending Archived Physical Campaigns** *(explicitly distinguished from validated suites; never fabricated)* | Future work roadmap (Sec. 6.8 & Sec. 7) | Planned next hardware archive |

## 2. One-Command Cross-Platform Reproduction (`EXP-1` through `EXP-6D`)

All scripts use relative paths (`Path(__file__).resolve()`) and require **only Python 3.10+ and `numpy`** (zero `scipy` or hardcoded OS paths):

```bash
pip install numpy
python benchmarks/exp1_hsalof.py
python benchmarks/exp2_lit_explore.py
python benchmarks/exp3_topp_cbf.py
python benchmarks/exp4_kast_map.py
python benchmarks/exp5_cerebrum_bench.py
python benchmarks/exp6_stress_e2e.py
python benchmarks/print_verified_tables.py
```

## 3. Re-Auditing Real Physical Jetson Logs (Suites 8–10, Fig. 11 & Table 13)

All real physical Jetson metrics (including the 16-bag / 6,582 s physical braking audit) are archived in `results/exp7_physical_jetson_audit.json` with SHA-256 prefixes of the source ROS 2 bag archives. When the raw bag archives are present locally in `diagnostics/20261023_handoff/`, regenerate via:

```bash
python benchmarks/audit_physical_jetson_data.py --jetson-root /path/to/luckrobot_v2
```

All pre-computed deterministic outputs are archived in `results/` with integrity checksums verified in `SHA256SUMS.txt`.
