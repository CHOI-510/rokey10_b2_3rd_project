from pathlib import Path
import runpy
import sys

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / 'repair_openrmf'))
sys.path.insert(0, str(root / 'repair_control/test'))
runpy.run_path(str(root / 'repair_control/test/conftest.py'))
