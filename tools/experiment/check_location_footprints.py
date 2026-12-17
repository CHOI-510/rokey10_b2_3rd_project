#!/usr/bin/env python3
"""Sample candidate wait/park poses against the saved occupancy raster.

This is a static map check only. It does not validate paths, map registration,
robot-to-robot clearance, dynamic obstacles, or physical safety.
"""
import math
from pathlib import Path

import yaml


REPO = Path(__file__).resolve().parents[2]


def read_pgm(path):
    data = path.read_bytes()
    tokens, i = [], 0
    while len(tokens) < 4:
        while i < len(data) and data[i] in b" \t\r\n":
            i += 1
        if data[i:i + 1] == b"#":
            i = data.index(b"\n", i) + 1
            continue
        start = i
        while i < len(data) and data[i] not in b" \t\r\n":
            i += 1
        tokens.append(data[start:i].decode("ascii"))
    magic, width, height, maximum = tokens
    if magic != "P5" or int(maximum) > 255:
        raise ValueError("Expected 8-bit binary PGM (P5)")
    while i < len(data) and data[i] in b" \t\r\n":
        i += 1
    return int(width), int(height), data[i:]


def main():
    map_path = REPO / "robotics/repair_navigation/maps/shop.yaml"
    meta = yaml.safe_load(map_path.read_text(encoding="utf-8"))
    width, height, pixels = read_pgm(map_path.parent / meta["image"])
    if len(pixels) != width * height:
        raise ValueError("PGM pixel count does not match map dimensions")
    resolution = float(meta["resolution"])
    origin_x, origin_y, origin_yaw = map(float, meta["origin"])
    c0, s0 = math.cos(origin_yaw), math.sin(origin_yaw)
    locations = yaml.safe_load((REPO / "repair_common/config/locations.yaml").read_text(
        encoding="utf-8"))["locations"]
    names = [name for name, pose in locations.items()
             if name.endswith("_wait") or "_park_" in name]
    half_length, half_width, step = 0.6, 0.5, resolution / 2
    failures = 0
    for name in names:
        pose = locations[name]
        occupied = unknown = outside = samples = 0
        for u in range(math.ceil(-half_length / step), math.floor(half_length / step) + 1):
            along = u * step
            for v in range(math.ceil(-half_width / step), math.floor(half_width / step) + 1):
                across = v * step
                x = pose["x"] + math.cos(pose["yaw"]) * along - math.sin(pose["yaw"]) * across
                y = pose["y"] + math.sin(pose["yaw"]) * along + math.cos(pose["yaw"]) * across
                dx, dy = x - origin_x, y - origin_y
                mx = c0 * dx + s0 * dy
                my = -s0 * dx + c0 * dy
                px = round(mx / resolution)
                py = height - 1 - round(my / resolution)
                samples += 1
                if not (0 <= px < width and 0 <= py < height):
                    outside += 1
                    continue
                value = pixels[py * width + px]
                occupancy = (255 - value) / 255
                if occupancy >= float(meta["occupied_thresh"]):
                    occupied += 1
                elif occupancy > float(meta["free_thresh"]):
                    unknown += 1
        print(f"{name},samples={samples},occupied={occupied},unknown={unknown},outside={outside}")
        failures += bool(occupied or unknown or outside)
    print(f"poses={len(names)},footprint=1.2x1.0 m,grid_step={step:.3f} m,failures={failures}")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
