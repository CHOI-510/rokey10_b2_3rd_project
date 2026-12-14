import ast
import json
import sys
from pathlib import Path
from xml.etree import ElementTree
from pxr import Gf, Usd, UsdGeom, UsdPhysics

base, front, urdf = sys.argv[1:]
names = ('mid_mount_joint', 'ur_base_joint', 'd455_mount_joint', 'd455_optical_joint')
def offsets(stage):
    return {j: [round(float(x), 6) for x in attr.Get()] if attr and attr.Get() is not None else None
            for j in names
            for attr in [stage.GetPrimAtPath('/World/robot1/joints/' + j).GetAttribute('physics:localPos0')]}
source = Usd.Stage.Open(base)
stage = Usd.Stage.Open(front)
doc = ElementTree.parse(urdf)
from_urdf = {j.attrib['name']: j.find('origin').attrib for j in doc.findall('joint') if j.attrib['name'] in names}
result = dict(urdf=from_urdf, source=offsets(source), front=offsets(stage))
path = Path('isaacpjt/repair_shop/perception/perception_grasp.py')
nodes = [n for n in ast.parse(path.read_text()).body
         if isinstance(n, ast.FunctionDef) and n.name in ('build_arm_pedestal', 'raise_arm_mount')]
import math
exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'))
result['raised_geometry'] = raise_arm_mount(stage, '/World/robot1', .25)
result['raised'] = offsets(stage)
assert result['front']['mid_mount_joint'] == [0.25, 0, 0.06]
assert abs(result['raised']['ur_base_joint'][2] - result['front']['ur_base_joint'][2] - .25) < 1e-6
print(json.dumps(result, indent=2))
(Path(__import__('os').environ['EXPERIMENT_RUN_DIR']) / 'offsets.json').write_text(json.dumps(result, indent=2) + '\n')
