"""
Cross-platform table verifier for LuckRobot v1.1-paper reproducibility package.
Reads EXP-1..EXP-7 JSON artifacts directly (no hardcoded absolute paths) and prints
every quantitative metric reported in Tables 4-13 of the Autonomous Robots manuscript.
"""
import argparse
import json
from pathlib import Path


def resolve_results_dir(cli_dir: str | None = None) -> Path:
    if cli_dir:
        return Path(cli_dir)
    here = Path(__file__).resolve().parent
    for cand in (here / "results", here.parent / "results"):
        if (cand / "exp1_hsalof.json").exists():
            return cand
    raise FileNotFoundError("Could not locate results/exp1_hsalof.json relative to script")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--results-dir", type=str, default=None)
    args = ap.parse_args()
    res_dir = resolve_results_dir(args.results_dir)

    d1_raw = json.loads((res_dir / "exp1_hsalof.json").read_text(encoding="utf-8"))
    d1 = d1_raw["results"]
    d2 = json.loads((res_dir / "exp2_lit_explore.json").read_text(encoding="utf-8"))
    d3 = json.loads((res_dir / "exp3_topp_cbf.json").read_text(encoding="utf-8"))["sweep"]
    d4 = json.loads((res_dir / "exp4_kast_map.json").read_text(encoding="utf-8"))
    d5 = json.loads((res_dir / "exp5_cerebrum.json").read_text(encoding="utf-8"))
    d6 = json.loads((res_dir / "exp6_stress_e2e.json").read_text(encoding="utf-8"))
    d7_path = res_dir / "exp7_physical_jetson_audit.json"
    d7 = json.loads(d7_path.read_text(encoding="utf-8")) if d7_path.exists() else None

    print("=== TABLE 4 (EXP-1 HS-ALOF: Recall / FalseClear / Ghosts / 3D TrajSafe A* / Consist / KiB) ===")
    for k in ["LiDAR-Only", "Naive-Merged-2D", "VoxelLayer-Decay", "VoxelLayer-Persistent",
              "HS-ALOF-NoObsClear", "HS-ALOF-Uncalib", "HS-ALOF"]:
        r = d1[k]
        cons = r.get("free_space_consistency_rate", r["collision_free_rate"])["mean"]
        print(f"  {k:22s} | Rec={r['overhang_recall']['mean']:5.1f}±{r['overhang_recall']['std']:.1f}% | "
              f"FC={r['false_clear_rate']['mean']:5.1f}% | Gh={r['ghost_cells']['mean']:5.1f} | "
              f"3DSafe(A*)={r['collision_free_rate']['mean']:5.1f}% | Cons={cons:5.1f}% | Mem={r['mem_kb']['mean']:5.1f} KiB")

    print("\n=== TABLE 6 (EXP-2 LIT-Explore Overall + Apt-2 Loop + Apt-4 DynRec) ===")
    ha = d2.get("hungarian_audit", {})
    if ha:
        print(f"  Hungarian Audit (Apt-2): n={ha['n_loop_closures']}, acc={ha['match_acc_pct']:.1f}%, "
              f"mean_W={ha['mean_affinity_W']:.2f}, runtime={ha['mean_runtime_ms']:.3f} ms")
    for k in ["Nearest-Frontier", "Explore-Lite", "TARE-2D", "FAEL-2D",
              "LIT-NoLoopReassoc", "LIT-NoBranchDFS", "LIT-NoOcclusionFSM", "LIT-Explore"]:
        ov = d2["overall"][k]
        a2 = d2["apartments"]["Apt2_Large3BRLoop"][k]
        a4 = d2["apartments"]["Apt4_DynamicDoor"][k]
        print(f"  {k:20s} | Cov={ov['final_cov']['mean']:5.1f}% | R95={ov['reached_95_pct']:5.1f}% | "
              f"T95={ov['time_to_95']['mean']:5.1f}s | Len={ov['path_len_m']['mean']:5.1f}m | "
              f"Bk={ov['backtracks']['mean']:4.1f} | Apt2_R95={a2['reached_95_pct']:5.1f}% | Apt4_DynRec={a4['dyn_recovery_pct']:5.1f}%")

    print("\n=== TABLE 7 (EXP-3 VP-DBSF at tau=0, 150, 250 ms) ===")
    for k in ["PP", "RPP", "DWB", "Ours-NoDelay", "Ours-NoCBF", "Ours-TOPP-CBF"]:
        r0, r150, r250 = d3[k]["0"], d3[k]["150"], d3[k]["250"]
        print(f"  {k:15s} | 0ms: {r0['cte_p50_cm']:5.2f}cm {r0['collision_free_pct']:5.1f}% {r0['mean_vel']:.2f}m/s | "
              f"150ms: {r150['cte_p50_cm']:5.2f}cm {r150['collision_free_pct']:5.1f}% {r150['mean_vel']:.2f}m/s | "
              f"250ms: {r250['cte_p50_cm']:5.2f}cm {r250['collision_free_pct']:5.1f}% {r250['mean_vel']:.2f}m/s")

    print("\n=== TABLES 8 & 9 (EXP-4 / 4B / 4C KAST-Map) ===")
    pa = d4["pillar_a"]["KAST-Map"]
    print(f"  Pillar A KAST-Map: {pa['vlm_frames']:.1f} frames (-{pa['token_reduction_pct']:.1f}% vs 2-cam, "
          f"-{pa['vs_single_rgb_save_pct']:.1f}% vs 1-cam), PostLC={pa['post_lc_err_cm']:.2f} cm, "
          f"F1={pa['cluster_f1_pct']:.1f}%, JSON={pa['actual_graph_json_kb']:.1f} KB, Total={pa['map_mb']:.2f} MB")
    for k, v in d4["pillar_b"].items():
        print(f"  Pillar B {k:14s}: Amb={v['ambiguous_acc_pct']:5.1f}% | All={v['overall_acc_pct']:5.1f}% | "
              f"Unnec={v['unnecessary_ask_pct']:5.1f}% | Turns={v['avg_turns']:.2f} (n={v['total_n']})")
    for k, v in d4["pillar_c"].items():
        print(f"  Pillar C {k:16s}: WallFail={v['wall_backside_fail_pct']:4.1f}% | Valid={v['valid_dock_rate_pct']:5.1f}% | "
              f"Dist={v['dist_err_m']:.3f}m | Ang={v['ang_err_deg']:.1f}deg")
    print(f"  EXP-4B Open-Set: {d4['exp4b_open_set_rejection']}")
    r4s = d4["exp4c_hard_disambiguation"]["r4_split"]
    print(f"  EXP-4C (R4 split: {r4s['clean_replies']} clean / {r4s['corrupted_replies']} corrupted):")
    for pol, v in d4["exp4c_hard_disambiguation"]["policies"].items():
        print(f"    {pol:15s} | R1={v['r1_qualified_unnec_ask_pct']:5.1f}% | R2={v['r2_underspec_acc_pct']:5.1f}% | "
              f"R3={v['r3_skewed_synonym_acc_pct']:5.1f}% | R4 C/W/SA/UA={v['r4_correct_disp_pct']:4.1f}/{v['r4_wrong_disp_pct']:4.1f}/{v['r4_safe_abort_pct']:4.1f}/{v['r4_unnec_abort_pct']:4.1f}% | "
              f"R5={v['r5_low_conf_safe_reject_pct']:5.1f}% | Turns={v['avg_turns_500q']:.2f}")

    print("\n=== TABLE 10 (EXP-5 Cerebrum ToolBatch + Streaming TTS) ===")
    for k, v in d5["tool_batch"].items():
        print(f"  ToolBatch k={k}: seq={v['seq_mean_ms']:.1f}ms -> ours={v['batch_mean_ms']:.1f}ms ({v['speedup_x']:.2f}x), race={v['unsafe_race_pct']:.1f}% -> {v['batch_race_pct']:.1f}%")
    tts = d5["streaming_tts"]
    print(f"  TTS: Blocking={tts['blocking_ttfa_ms']['mean']:.1f}ms -> Stream={tts['stream_3w_ttfa_ms']['mean']:.1f}ms (-{tts['ttfa_reduction_pct']:.1f}%), "
          f"DecErr={tts['naive_decimal_corrupt_pct']:.1f}%->{tts['safe_decimal_corrupt_pct']:.1f}%, "
          f"Stall@0.85={tts['rtf_contention_sweep']['0.85']['stall_1w_pct']:.1f}%->{tts['rtf_contention_sweep']['0.85']['stall_3w_pct']:.1f}%, "
          f"Stall@1.15={tts['rtf_contention_sweep']['1.15']['stall_1w_pct']:.1f}%->{tts['rtf_contention_sweep']['1.15']['stall_3w_pct']:.1f}%")

    print("\n=== TABLES 11 & 12 (EXP-6A..6D) ===")
    for k, v in d6["exp6a_e2e"].items():
        print(f"  EXP-6A {k:24s}: Succ={v['success']:5.1f}% | Exp={v['fail_explore']:4.1f} | Amb={v['fail_ambig']:4.1f} | Wall={v['fail_wall_dock']:4.1f} | OH={v['fail_overhang']:4.1f} | Ctrl={v['fail_ctrl']:4.1f}")
    for reg in ("in_assumption_H1_H3", "out_of_assumption_stress"):
        sub = d6["exp6d_highspeed_cbf"][reg]
        print(f"  EXP-6D [{reg}]:")
        for ctrl in ("RPP", "RPP-Tuned", "Ours-NoDelay", "Ours-TOPP-CBF"):
            c0, c150, c250 = sub[ctrl]["0"], sub[ctrl]["150"], sub[ctrl]["250"]
            extra = f" H1&H3@250={c250.get('h1_and_h3_met')}" if "h1_and_h3_met" in c250 else ""
            print(f"    {ctrl:14s} | Safe 0/150/250={c0['safe_pct']:5.1f}/{c150['safe_pct']:5.1f}/{c250['safe_pct']:5.1f}% | "
                  f"v={c0['mean_v']:.3f}/{c150['mean_v']:.3f}/{c250['mean_v']:.3f} m/s{extra}")

    if d7 and "physical_braking_16bag_audit" in d7:
        br = d7["physical_braking_16bag_audit"]
        print("\n=== PHYSICAL 16-BAG BRAKING AUDIT (Suite 9 / Table 2) ===")
        print(f"  Scanned {br['total_bags_scanned']} bags ({br['total_duration_s']:.1f} s), max_vx={br['max_ekf_vx_ms']:.3f} m/s, "
              f"n_stops>=0.25m/s={br['n_stops_from_ge_025_ms']}, peak200ms={br['peak_200ms_motor_decel_range_top2_ms2']} m/s^2, "
              f"e2e_avg={br['e2e_avg_decel_range_top2_ms2']} m/s^2, CM_zero_cuts={len(br['collision_monitor_zero_cut_stops'])}")


if __name__ == "__main__":
    main()
