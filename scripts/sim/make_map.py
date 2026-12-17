#!/usr/bin/env python3
"""Draw room.yaml as a Nav2 map whose frame equals the sim world: make_map.py <output directory>."""

import os
import sys

import numpy as np
import yaml

RESOLUTION = 0.05
ORIGIN = (-3.2, -4.2)
SIZE = (10.4, 8.4)
FREE, OCCUPIED = 254, 0


def main():
    with open(os.path.join(os.path.dirname(os.path.realpath(__file__)), 'room.yaml')) as f:
        room = yaml.safe_load(f)
    width, height = (round(s / RESOLUTION) for s in SIZE)
    x = ORIGIN[0] + (np.arange(width) + 0.5) * RESOLUTION
    y = ORIGIN[1] + (np.arange(height) + 0.5) * RESOLUTION
    grid = np.full((height, width), FREE, dtype=np.uint8)
    for cx, cy, sx, sy in room['boxes'].values():
        inside_x = np.abs(x - cx) <= sx / 2
        inside_y = np.abs(y - cy) <= sy / 2
        grid[np.ix_(inside_y, inside_x)] = OCCUPIED

    directory = sys.argv[1]
    os.makedirs(directory, exist_ok=True)
    with open(os.path.join(directory, 'sim_room.pgm'), 'wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode())
        f.write(np.flipud(grid).tobytes())  # image rows run from the top, map rows from the bottom
    with open(os.path.join(directory, 'sim_room.yaml'), 'w') as f:
        yaml.safe_dump({
            'image': 'sim_room.pgm', 'mode': 'trinary', 'resolution': RESOLUTION,
            'origin': [*ORIGIN, 0], 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25,
        }, f)
    print(os.path.join(directory, 'sim_room.yaml'))


if __name__ == '__main__':
    main()
