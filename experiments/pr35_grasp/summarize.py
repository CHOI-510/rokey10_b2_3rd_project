"""Collect reviewed PR #35 run metadata, physical metrics and comparison plot."""
import csv
import json
import shutil
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

evidence, output = map(Path, sys.argv[1:])
rows = []
for metadata in sorted(evidence.glob("pr35_*/*/metadata.json")):
    run = metadata.parent
    summary = run / "summary.json"
    if not summary.is_file():
        continue
    destination = output / run.name
    destination.mkdir(parents=True, exist_ok=True)
    for file in (metadata, summary):
        shutil.copy2(file, destination / file.name)
    if (run / "config").is_dir():
        shutil.copytree(run / "config", destination / "config", dirs_exist_ok=True)
    if not (run / "artifacts/result.json").is_file():
        continue
    result = json.loads((run / "artifacts/result.json").read_text())
    metrics = result["metrics"]
    placement = metrics.get("base_place_judge") or {}
    plate = [contact for contact in result.get("collision_audit", {}).get("contacts", [])
             if contact["step"] == "verify"
             and any(path.endswith("/place_tray/plate") for path in contact["colliders"])]
    row = dict(
        run_id=run.name,
        scenario=run.parent.name.removeprefix("pr35_"),
        verdict=result["verdict"],
        reason=result["reason"],
        sim_s=result["sim_seconds"],
        app_wall_s=result["wall_seconds"],
        plate_contact=bool(plate) if placement else None,
        seat_ok=metrics.get("place_success"),
        drift_2s_mm=placement.get("hold_2s_move_mm"),
        tilt_deg=placement.get("tilt_vs_rest_deg"),
        unexpected_pairs_by_step=result.get("collision_audit_unexpected_n"),
        drill_inner_knuckle=None,
    )
    rows.append(row)
    lower = metrics.get("force_summary", {}).get("lower")
    details = dict(row, lower_force=lower, lower_cart_speed_mps=metrics.get("lower_cart_speed_mps"),
                   drop_at=metrics.get("drop_at"),
                   drop_item_tcp_distance_m=metrics.get("drop_item_tcp_dist_m"),
                   lower_slip_max_m=metrics.get("lower_slip_max_m"),
                   base_place_judge=placement or None, plate_verify=plate,
                   unexpected_contacts=result.get("collision_audit", {}).get("unexpected"),
                   start_arm_deg=metrics.get("start_arm_deg"),
                   failed_step=metrics.get("failed_step"),
                   lift_rise_min_m=metrics.get("lift_rise_min_m"))
    (destination / "physics_metrics.json").write_text(json.dumps(details, indent=2) + "\n")

with (output / "physics_comparison.csv").open("w", newline="") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)

fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
labels = [f"{r['scenario'].split('_')[0]}\n{r['run_id'][-8:]}" for r in rows]
for axis, field, threshold, label in zip(
    axes, ("drift_2s_mm", "tilt_deg"), (5, 10), ("2 s drift (mm)", "Tilt (deg)"), strict=True
):
    axis.axhline(threshold, color="gray", linestyle="--", label="Limit")
    count = 0
    ceiling = max([threshold, *(r[field] for r in rows if r[field] is not None)])
    for index, row in enumerate(rows):
        if (value := row[field]) is None:
            axis.scatter(index, 0, color="firebrick", marker="x")
            axis.annotate("No sample", (index, 0), xytext=(0, 8),
                          textcoords="offset points", ha="center", fontsize=7)
            continue
        count += 1
        axis.bar(index, value, color="steelblue")
        axis.annotate(f"{value:.2f}", (index, value), xytext=(0, 3),
                      textcoords="offset points", ha="center", fontsize=8)
    axis.set(xticks=range(len(rows)), xticklabels=labels, ylabel=label,
             ylim=(-threshold * 0.04, ceiling * 1.1), title=f"Spanner runs, n={count}")
    axis.legend(loc="upper right")
fig.savefig(output / "physics_comparison.png", dpi=130)
