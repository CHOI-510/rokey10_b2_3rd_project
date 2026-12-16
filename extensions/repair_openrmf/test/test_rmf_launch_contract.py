"""Guard the pinned adapter's RMF waypoint MoveTo mode contract."""
import ast
from pathlib import Path


LAUNCH = Path(__file__).resolve().parents[3] / 'extensions/repair_openrmf/launch/rmf.launch.py'


def test_rmf_launch_defaults_to_transit_and_final_move_modes():
    tree = ast.parse(LAUNCH.read_text(encoding='utf-8'))
    declarations = [node for node in ast.walk(tree)
                    if isinstance(node, ast.Call)
                    and isinstance(node.func, ast.Name)
                    and node.func.id == 'DeclareLaunchArgument'
                    and node.args and isinstance(node.args[0], ast.Constant)
                    and node.args[0].value == 'move_mode']
    assert len(declarations) == 1
    default = next(keyword.value for keyword in declarations[0].keywords
                   if keyword.arg == 'default_value')
    assert isinstance(default, ast.Constant) and default.value == 'true'

    literals = [node.value for node in ast.walk(tree)
                if isinstance(node, ast.Constant) and isinstance(node.value, str)]
    assert 'move_mode_enabled' in literals
    assert 'move_mode' in literals
