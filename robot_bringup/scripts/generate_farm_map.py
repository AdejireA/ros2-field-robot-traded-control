#!/usr/bin/env python3
"""
Generate a Nav2 occupancy grid map from known farm.sdf geometry.

This avoids SLAM entirely — the map is constructed directly from the
known positions of walls, crop rows, and obstacles as defined in
farm_world/worlds/farm.sdf.

Usage:
  python3 generate_farm_map.py [output_dir]
  Default output: ~/ros2_ws/src/nav2_config/maps/
"""

import os
import sys
import numpy as np
from PIL import Image

# Farm geometry from farm.sdf
WALL_X = 11.0
WALL_Y = 12.0
CROP_ROWS = [-8, -4, 0, 4, 8]

# Each crop row is now a physical cultivation ridge (farm.sdf: crop_ridge_r0..r4)
# carrying a dense maize row (19 plants at 1 m spacing, y = -9 .. 9). The row is
# rasterised as ONE continuous occupied band per row rather than a discrete box
# per plant: the ridge + dense planting is a continuous non-traversable crop-row
# boundary, and the old discrete boxes left ~0.7 m planner-traversable gaps
# between plants that never reflected reality. The band's x-width (0.60 m) is
# unchanged from the old per-plant CROP_SIZE, so corridor clearance is identical
# to the pre-ridge map. The ridge's physical collision strip (0.30 m) sits well
# inside this band.
ROW_BAND_WIDTH = 0.60   # m, occupied band width per crop row (x)
ROW_BAND_HALF_Y = 9.5   # m, ridge/row half-length (y): band spans -9.5 .. 9.5

# Phase B1 DECISION (option A, FARM_REDESIGN_NOTES.md §4.1), unaffected by
# the later three-aisle redesign that moved the obstruction from Corridor 1
# to Corridor 3 (currently centre 1.30,0.0, 2.0 m wide since the 2026-09-05 redesign -- see experiment_common.py
# OBSTRUCTION_CENTER, the single source of truth): the Condition B
# obstruction (obstacle_rock) is DELIBERATELY ABSENT from this list and,
# since Phase B1-fix, no longer even lives in farm.sdf — it is spawned at
# runtime only for Condition B (robot_bringup/launch/experiment.launch.py,
# spawn_rock:=true; farm_world/models/obstacle_rock/). It is physical +
# collidable in Gazebo but must never appear in the planning map, so Nav2
# plans straight through it and does not self-avoid (the obstacle layer
# stays disabled by project design) — the operator must intervene. See
# EXPERIMENT_PROTOCOL.md §3-4.
OBSTACLES = []

RESOLUTION = 0.05  # m/pixel
X_MIN, X_MAX = -13.0, 13.0
Y_MIN, Y_MAX = -14.0, 14.0

def world_to_pixel(wx, wy, width, height):
    px = int((wx - X_MIN) / RESOLUTION)
    py = int((Y_MAX - wy) / RESOLUTION)
    return px, py

def draw_box(grid, cx, cy, sx, sy):
    height, width = grid.shape
    for wx in np.arange(cx - sx/2, cx + sx/2, RESOLUTION):
        for wy in np.arange(cy - sy/2, cy + sy/2, RESOLUTION):
            px, py = world_to_pixel(wx, wy, width, height)
            if 0 <= py < height and 0 <= px < width:
                grid[py, px] = 0

def draw_wall(grid, x1, y1, x2, y2, thickness=0.4):
    if x1 == x2:
        draw_box(grid, x1, (y1+y2)/2, thickness, abs(y2-y1)+thickness)
    else:
        draw_box(grid, (x1+x2)/2, y1, abs(x2-x1)+thickness, thickness)

def main():
    outdir = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser(
        '~/ros2_ws/src/nav2_config/maps')
    os.makedirs(outdir, exist_ok=True)

    width = int((X_MAX - X_MIN) / RESOLUTION)
    height = int((Y_MAX - Y_MIN) / RESOLUTION)
    grid = np.full((height, width), 205, dtype=np.uint8)

    # Walls
    draw_wall(grid, -WALL_X, WALL_Y, WALL_X, WALL_Y, 0.4)
    draw_wall(grid, -WALL_X, -WALL_Y, WALL_X, -WALL_Y, 0.4)
    draw_wall(grid, -WALL_X, -WALL_Y, -WALL_X, WALL_Y, 0.4)
    draw_wall(grid, WALL_X, -WALL_Y, WALL_X, WALL_Y, 0.4)

    # Crop rows — one continuous occupied band per ridge/row
    for rx in CROP_ROWS:
        draw_box(grid, rx, 0.0, ROW_BAND_WIDTH, 2 * ROW_BAND_HALF_Y)

    # Obstacles
    for obs in OBSTACLES:
        draw_box(grid, obs['x'], obs['y'], obs['sx'], obs['sy'])

    # Save
    outpath = os.path.join(outdir, 'farm_map')
    img = Image.fromarray(grid)
    img.save(outpath + '.pgm')

    with open(outpath + '.yaml', 'w') as f:
        f.write(f"image: farm_map.pgm\n")
        f.write(f"mode: trinary\n")
        f.write(f"resolution: {RESOLUTION}\n")
        f.write(f"origin: [{X_MIN}, {Y_MIN}, 0.0]\n")
        f.write(f"negate: 0\n")
        f.write(f"occupied_thresh: 0.65\n")
        f.write(f"free_thresh: 0.25\n")

    print(f'Map generated: {width}x{height} pixels, {RESOLUTION}m/pix')
    print(f'Saved: {outpath}.pgm, {outpath}.yaml')

if __name__ == '__main__':
    main()
