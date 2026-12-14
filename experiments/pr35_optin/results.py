import csv
import json
import shutil
import sys
from pathlib import Path

evidence, output = map(Path, sys.argv[1:])
rows = []
for record in sorted(evidence.glob("pr35_*/*/metadata.json")):
    run = record.parent
    summary_path = run / "summary.json"
    if not summary_path.exists():
        continue
    summary = json.loads(summary_path.read_text())
    target = output / run.name
    target.mkdir(parents=True, exist_ok=True)
    for file in (record, summary_path):
        shutil.copy2(file, target / file.name)
    result = run / "artifacts/result.json"
    if not result.exists():
        continue
    result = json.loads(result.read_text())
    metrics = result.get("metrics", {})
    placement = metrics.get("base_place_judge", {})
    plate_contact = any(key.endswith("/plate") for key in placement.get("item_tray_contacts_verify", {}))
    rows.append(dict(run=run.name, exit_code=summary["exit_code"], verdict=result["verdict"],
                     plate_contact=plate_contact, drift_2s_mm=placement.get("hold_2s_move_mm"),
                     tilt_deg=placement.get("tilt_vs_rest_deg"),
                     unexpected_contacts=result.get("collision_audit_unexpected_n"),
                     home_return=any(step[0] == "swing_back" for step in metrics.get("steps_done", [])),
                     sim_s=result.get("sim_seconds"), wall_s=summary.get("wall_elapsed_s")))
if rows:
    with (output / "physics.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (output / "physics.json").write_text(json.dumps(rows, indent=2) + "\n")
