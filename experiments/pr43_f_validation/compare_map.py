"""Compare map cells at existing robot stops with trial payload support positions."""
import math
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]


def main():
    maps = ROOT / 'repair_navigation/maps'
    cfg = yaml.safe_load((maps / 'shop.yaml').read_text())
    locations = yaml.safe_load((ROOT / 'repair_common/config/locations.yaml').read_text())
    sim = yaml.safe_load((ROOT / 'isaacpjt/repair_shop/sim_config.yaml').read_text())
    origin_x, origin_y, yaw = cfg['origin']
    resolution = cfg['resolution']
    if yaw != 0.0 or cfg['negate'] != 0:
        raise ValueError('comparison expects this repository’s unrotated, non-negated map')
    with (maps / cfg['image']).open('rb') as stream:
        if stream.readline().strip() != b'P5':
            raise ValueError('expected binary PGM')
        width, height = map(int, stream.readline().split())
        if int(stream.readline()) != 255:
            raise ValueError('expected 8-bit PGM')
        pixels = stream.read()
        if len(pixels) != width * height:
            raise ValueError('invalid pixel count')

    def cell(x, y):
        col = math.floor((x - origin_x) / resolution)
        row = height - 1 - math.floor((y - origin_y) / resolution)
        if not (0 <= col < width and 0 <= row < height):
            return 'OUTSIDE'
        occupancy = 1 - pixels[row * width + col] / 255
        if occupancy > cfg['occupied_thresh']:
            return 'OCCUPIED'
        return 'FREE' if occupancy < cfg['free_thresh'] else 'UNKNOWN'

    print('item,stop,stop_cell,support_cell,horizontal_separation_m')
    for item, spec in sim['unified_env']['trial_items'].items():
        stop = locations['items'][item]['pick_from']
        pose = locations['locations'][stop]
        xy = (pose['x'], pose['y'])
        support = spec['xy_m']
        print(f'{item},{stop},{cell(*xy)},{cell(*support)},{math.dist(xy, support):.3f}')


if __name__ == '__main__':
    main()
