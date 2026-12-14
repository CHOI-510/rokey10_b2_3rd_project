import argparse
import ast
import itertools
import re
import shlex
import subprocess
import sys
from pathlib import Path
from unittest.mock import patch

import numpy as np
import yaml

root = Path("isaacpjt/repair_shop")
perception = root / "perception"
main = "f5ebecaf"
def read(name, baseline=False):
    path = perception / name
    return subprocess.check_output(["git", "show", f"{main}:{path}"], text=True) if baseline else path.read_text()

common = shlex.split(re.search(r'COMMON="(.*?)"', read("README.md"), re.S)[1].replace(chr(92) + chr(10), " "))
items = ("spanner", "socket_wrench", "drill")
readme_args = {item: shlex.split(re.search(
    rf"^\./run_case\.sh --item {item} \$COMMON (.+)$", read("README.md"), re.M
)[1]) for item in items}
baseline_args = "--tray-mount base --support flat --plane-aware --grip-fixed-n 25 --offset -0.03 0.04 --dyaw -40 --timeout 800 --place-at tray".split()
for path in sorted(perception.glob("*.py")) + [root / "grasp_standalone.py", root / "arm_motion.py", root / "grasp_diag.py"]:
    compile(path.read_text(), str(path), "exec")
for baseline in (True, False):
    source = read("perception_grasp.py", baseline)
    compile(source, "perception_grasp.py", "exec")
    parser_globals = {"__file__": str((perception / "perception_grasp.py").resolve()), "__doc__": ""}
    for node in ast.parse(source).body:
        exec(compile(ast.Module(body=[node], type_ignores=[]), "perception_grasp.py", "exec"), parser_globals)
        if isinstance(node, ast.FunctionDef) and node.name == "parse_own":
            break
    profile_path = Path(sys.argv[1]) / ("main.yaml" if baseline else "pr.yaml")
    profile_path.write_text(read("grasp_profiles.yaml", baseline))
    profiles = yaml.safe_load(profile_path.read_text())
    parse_own = parser_globals["parse_own"]
    with patch.object(argparse.ArgumentParser, "set_defaults", autospec=True) as defaults:
        with patch.object(sys, "argv", ["cpu", "--out", str(profile_path.parent), "--profiles", str(profile_path)]):
            parse_own()
        parser = defaults.call_args.args[0]
    known = {a.dest for a in parser._actions}
    for profile in profiles.values():
        assert set(profile.get("args", {})) <= known, profile
    with patch.object(sys, "argv", ["cpu", "--out", str(profile_path.parent),
                                     "--profiles", str(profile_path), "--pad-model", "usd"]):
        usd_options, _ = parse_own()
    assert usd_options.pad_model == "usd"
    if not baseline:
        assert usd_options.pad_cap == "none", "legacy --pad-model usd inherits a cap and aborts"
        with patch.object(sys, "argv", ["cpu", "--out", str(profile_path.parent),
                                         "--profiles", str(profile_path), "--pad-model", "usd", "--pad-cap", "taper"]):
            conflicting, _ = parse_own()
        assert conflicting.pad_cap == "taper"
    gs_tree = ast.parse((root / "grasp_standalone.py").read_text())
    gs_parser = next(n for n in gs_tree.body if isinstance(n, ast.FunctionDef) and n.name == "parse_args")
    parser_globals.update({name: "" for name in {n.id for n in ast.walk(gs_parser) if isinstance(n, ast.Name) and n.id.isupper()}})
    exec(compile(ast.Module(body=[gs_parser], type_ignores=[]), "grasp_standalone.py", "exec"), parser_globals)
    for item in items:
        cases = [baseline_args, []]
        if not baseline:
            cases.append(common + readme_args[item])
        for index, args in enumerate(cases):
            with patch.object(sys, "argv", ["cpu", "--out", str(profile_path.parent), "--profiles", str(profile_path), "--item", item, *args]):
                options, rest = parse_own()
            with patch.object(sys, "argv", ["cpu", *rest]):
                gs, extra = parser_globals["parse_args"]()
            assert not extra, extra
            if not baseline:
                assert options.pad_cap == "taper" and options.mimic_damping == 0.7
            if index == 2:
                assert options.arm_raise == 0.25 and options.support_height == 0.80
                assert options.start_home and options.home_pan == 180
                assert gs.mimic_freq == (2500 if item == "spanner" else 25000)
            fields = ["tray_mount", "support_height", "arm_raise", "pad_model", "pad_cap", "mimic_damping", "grip_fixed_n", "pad_compliant_k"]
            print("main" if baseline else "PR", item, index, {key:getattr(options,key,None) for key in fields}, gs.mimic_freq)
    subprocess.run(["bash", "-n"], input=read("run_case.sh", baseline), text=True, check=True)
subprocess.run(["git", "diff", "--check", "origin/main...HEAD"], check=True)
subprocess.run(["git", "diff", "--check"], check=True)
mesh = ast.parse((perception / "convex_clearance.py").read_text())
gjk = {"np": np, "combinations": itertools.combinations, "product": itertools.product}
for node in mesh.body:
    if isinstance(node, ast.FunctionDef) and node.name in ("_closest_simplex", "convex_distance"):
        exec(compile(ast.Module(body=[node], type_ignores=[]), "convex_clearance.py", "exec"), gjk)
cube = np.array(list(itertools.product((0., 1.), repeat=3)))
for dx, target in ((0.5, 0), (1, 0), (1.5, 0.5)):
    assert np.isclose(gjk["convex_distance"](cube, cube + [dx, 0, 0], 10), target)
print("GJK 3/3", sys.version, "yaml", yaml.__version__)
