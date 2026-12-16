import argparse
import json
from pathlib import Path
from pxr import Usd

parser = argparse.ArgumentParser(description='Compare the original ROS 2 graph bindings')
parser.add_argument('main_usd', type=Path)
parser.add_argument('pr112_usd', type=Path)
args = parser.parse_args()
for label, path in [('main', args.main_usd), ('pr112', args.pr112_usd)]:
    stage = Usd.Stage.Open(str(path))
    graph = stage.GetPrimAtPath('/World/Robot1ROS2')
    assert graph and graph.IsActive()
    assert stage.GetPrimAtPath('/World/robot1/chassis_link/RtxLidar').IsActive()
    nodes = {}
    for node in graph.GetChildren():
        fields = {}
        for attr in node.GetAttributes():
            key = attr.GetName()
            if key.startswith('inputs:') and any(k in key.lower() for k in ('topic', 'namespace', 'frame')):
                fields[key] = str(attr.Get())
        for rel in node.GetRelationships():
            if rel.GetName().startswith('inputs:'):
                fields[rel.GetName()] = [str(p) for p in rel.GetTargets()]
        if fields:
            nodes[node.GetName()] = fields
    print(json.dumps({'snapshot': label, 'prim': str(graph.GetPath()), 'nodes': nodes}, ensure_ascii=False))
    assert 'LaserTF' in nodes
