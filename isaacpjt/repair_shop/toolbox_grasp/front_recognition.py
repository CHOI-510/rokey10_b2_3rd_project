"""Project PR #106 model masks and select an approach from a saved RGB-D scan."""
import argparse
import json
from pathlib import Path

import numpy as np

from .scan_geometry import approach_goal, choose_target, project_mask_center, suppress_cross_class


def project_detections(scan_dir, depth, camera, min_pixels, on_invalid=lambda *_: None):
    records = json.loads((scan_dir / 'detections.json').read_text())
    detected = []
    for record in records:
        try:
            xyz = project_mask_center(
                np.load(scan_dir / record['mask']), depth, *camera['intrinsics'],
                camera['rotation'], camera['position'], min_pixels,
            )
        except ValueError as exc:
            on_invalid(record, exc)
            continue
        detected.append({**record, 'world': xyz.tolist()})
    return suppress_cross_class(detected)


def select_approach(detections, item, robot_xy, forward, yaw, standoff):
    selected = choose_target(detections, item, robot_xy)
    # Original front face to center correction for the 110 mm body.
    center = np.asarray(selected['world'][:2]) + np.asarray(forward) * 0.055
    return selected, center, approach_goal(center, yaw, standoff)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('detections', type=Path)
    parser.add_argument('item', choices=['toolbox_A', 'toolbox_B'])
    args = parser.parse_args()
    capture = json.loads((args.capture / 'front_camera.json').read_text())
    depth = np.load(args.capture / 'front_depth.npy')
    detections = project_detections(args.detections, depth, capture, capture['min_depth_pixels'])
    selected, center, goal = select_approach(
        detections, args.item, capture['robot_xy'], capture['forward'],
        capture['yaw'], capture['standoff'],
    )
    print(json.dumps({'selected': selected, 'store_xy': center.tolist(), 'approach_goal': goal}))


if __name__ == '__main__':
    main()
