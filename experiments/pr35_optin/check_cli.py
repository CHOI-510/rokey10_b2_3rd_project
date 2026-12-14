import ast
import subprocess
import sys
from pathlib import Path
from unittest.mock import patch

root = Path("isaacpjt/repair_shop/perception")
path = root / "perception_grasp.py"
main = subprocess.check_output(["git", "show", f"origin/main:{path}"], text=True)
current = path.read_text()
for source in (main, current):
    compile(source, str(path), "exec")
assert (root / "grasp_profiles.yaml").read_bytes() == subprocess.check_output(
    ["git", "show", f"origin/main:{root / 'grasp_profiles.yaml'}"])
def parser(source):
    namespace = {"__file__": str(path.resolve()), "__doc__": ""}
    for node in ast.parse(source).body:
        exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), "exec"), namespace)
        if isinstance(node, ast.FunctionDef) and node.name == "parse_own":
            return namespace["parse_own"]
def parse(fn, args):
    with patch.object(sys, "argv", ["perception_grasp.py", "--out", "/tmp", *args]):
        items, rest = fn()
    return vars(items), rest
baseline, revised = map(parser, (main, current))
base_cmd = "--tray-mount base --support flat --plane-aware --grip-fixed-n 25 --offset -0.03 0.04 --dyaw -40 --timeout 800 --place-at tray".split()
for item in ("spanner", "socket_wrench", "drill"):
    for options in ([], base_cmd, ["--pad-model", "usd", "--mimic-freq", "0"]):
        args = ["--item", item, *options]
        expected, before = parse(baseline, args)
        actual, after = parse(revised, args)
        assert actual.pop("spanner_080") is False
        assert (expected, before) == (actual, after), (item, options)
        print(item, options, "identical")
c, rest = parse(revised, ["--spanner-080", "--offset", "-0.03", "0.04", "--dyaw", "-40"])
assert c["spanner_080"] and c["support_height"] == .80 and c["grip_fixed_n"] == 30
assert c["tray_mount"] == "base" and c["support"] == "flat" and c["plane_aware"] and not rest
for args in (["--item", "socket_wrench"], ["--item", "drill"], ["--pad-model", "usd"]):
    try:
        parse(revised, ["--spanner-080", *args])
    except SystemExit as exc:
        assert exc.code == 2
    else:
        raise AssertionError(args)
for shell in (root / "run_case.sh", Path("experiments/pr35_grasp/gpu.sh")):
    subprocess.run(["bash", "-n", shell], check=True)
subprocess.run(["git", "diff", "--check"], check=True)
print("CLI/YAML/Python/shell/diff PASS")
