"""
Verify and print all manuscript benchmark tables (EXP-1 through EXP-6D)
directly from ../results/*.json with portable relative paths.
"""
import json
from pathlib import Path

RES_DIR = Path(__file__).resolve().parent.parent / "results"

d1 = json.loads((RES_DIR / "exp1_hsalof.json").read_text(encoding="utf-8"))["results"]
d2 = json.loads((RES_DIR / "exp2_lit_explore.json").read_text(encoding="utf-8"))
d3 = json.loads((RES_DIR / "exp3_topp_cbf.json").read_text(encoding="utf-8"))["sweep"]
d4 = json.loads((RES_DIR / "exp4_kast_map.json").read_text(encoding="utf-8"))
d5 = json.loads((RES_DIR / "exp5_cerebrum.json").read_text(encoding="utf-8"))
d6 = json.loads((RES_DIR / "exp6_stress_e2e.json").read_text(encoding="utf-8"))

print("TABLE (HS-ALOF, EXP-1):")
for k in ["LiDAR-Only", "Naive-Merged-2D", "VoxelLayer-Decay", "HS-ALOF-NoObsClear", "HS-ALOF-Uncalib", "HS-ALOF"]:
    r = d1[k]
    print(f"  {k:20s} & {r['overhang_recall']['mean']:.1f} +/- {r['overhang_recall']['std']:.1f} & {r['false_clear_rate']['mean']:.1f} & {r['ghost_cells']['mean']:.1f} & {r['collision_free_rate']['mean']:.1f} & {r['mem_kb']['mean']:.1f}")

print("\nTABLE (LIT-Explore Overall + Apt4 DynRec + Apt2 LoopClosure, EXP-2):")
for k in ["Nearest-Frontier", "Explore-Lite", "TARE-2D", "FAEL-2D", "LIT-NoLoopReassoc", "LIT-NoBranchDFS", "LIT-NoOcclusionFSM", "LIT-Explore"]:
    ov = d2["overall"][k]
    a2 = d2["apartments"]["Apt2_Large3BRLoop"][k]
    a4 = d2["apartments"]["Apt4_DynamicDoor"][k]
    print(f"  {k:20s} & Cov={ov['final_cov']['mean']:.1f}% & R95={ov['reached_95_pct']:.1f}% & T95={ov['time_to_95']['mean']:.1f}s & Len={ov['path_len_m']['mean']:.1f}m & Bk={ov['backtracks']['mean']:.1f} & Apt2_R95={a2['reached_95_pct']:.0f}% & Apt4_Rec={a4['dyn_recovery_pct']:.0f}%")

print("\nTABLE (VP-DBSF Delay Sweep at tau=0, 150, 250 ms, EXP-3):")
for k in ["PP", "RPP", "DWB", "Ours-NoDelay", "Ours-NoCBF", "Ours-TOPP-CBF"]:
    r0, r150, r250 = d3[k]["0"], d3[k]["150"], d3[k]["250"]
    print(f"  {k:15s} | t0: {r0['cte_p50_cm']:.2f}cm {r0['collision_free_pct']:.1f}% {r0['mean_vel']:.2f}m/s | t150: {r150['cte_p50_cm']:.2f}cm {r150['collision_free_pct']:.1f}% {r150['mean_vel']:.2f}m/s | t250: {r250['cte_p50_cm']:.2f}cm {r250['collision_free_pct']:.1f}% {r250['mean_vel']:.2f}m/s")

print("\nTABLE (KAST-Map Pillars A, B, C, EXP-4):")
print("  A:", d4["pillar_a"])
print("  B:", d4["pillar_b"])
print("  C:", d4["pillar_c"])
if "exp4b_open_set_rejection" in d4:
    print("  EXP-4B (Open-Set Rejection):", d4["exp4b_open_set_rejection"])
if "exp4c_hard_disambiguation" in d4:
    print("\nTABLE (KAST-Map Hard Disambiguation Regimes, EXP-4C):")
    print(" ", d4["exp4c_hard_disambiguation"])

print("\nTABLE (Cerebrum ToolBatch + Streaming TTS, EXP-5):")
print("  ToolBatch:", d5["tool_batch"])
print("  TTS:", d5["streaming_tts"])

print("\nTABLE (Stress & Stage-Compounding Sensitivity, EXP-6):")
print("  Keys:", list(d6.keys()))
