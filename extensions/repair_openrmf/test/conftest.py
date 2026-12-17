from pathlib import Path
import runpy
import sys

root = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(root / 'extensions/repair_openrmf'))
sys.path.insert(0, str(root / 'operations/repair_control/test'))
runpy.run_path(str(root / 'operations/repair_control/test/conftest.py'))
