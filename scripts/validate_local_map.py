#!/usr/bin/env python3
import argparse
import json
import os
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from mpl_toolkits.mplot3d import Axes3D

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / 'src' / 'jackal_gen3lite_teleop'))
from jackal_gen3lite_teleop import whole_body_core as core
from jackal_gen3lite_teleop.local_map import LocalMap


def summarize(values, keys=('mean', 'median', 'p95')):
    if not len(values):
        return {}
    data = np.asarray(values, dtype=float)
    result = {'mean': float(np.mean(data)), 'median': float(np.median(data)),
              'p95': float(np.percentile(data, 95))}
    return {key: result[key] for key in keys}


def build_from_session(session, resolution):
    import cv2
    import xacro
    urdf = xacro.process_file(str(REPO_ROOT / 'config' / 'robot.urdf.xacro')).toxml()
    robot = core.Robot(urdf)
    records = json.loads((Path(session) / 'poses.json').read_text())
    records.sort(key=lambda record: record['index'])
    local_map = LocalMap(resolution=resolution)
    timings = []
    for record in records:
        depth = np.load(str(Path(session) / record['depth']))
        image = cv2.imread(str(Path(session) / record['rgb']))
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        intrinsic = np.asarray(record['intrinsics'], dtype=float).reshape(3, 3)
        pose = np.asarray(record['camera_pose'], dtype=float)
        base = tuple(record['base'])
        joints = np.asarray(record['joints'], dtype=float)
        started = time.monotonic()
        local_map.integrate(depth, intrinsic, pose, rgb, robot, base, joints)
        timings.append(time.monotonic() - started)
    return local_map, timings


def box_surface_samples(low, high, spacing):
    points = []
    for low_box, high_box in zip(low, high):
        for axis in range(3):
            spans = [dim for dim in range(3) if dim != axis]
            axes_values = []
            for dim in spans:
                count = max(2, int(np.ceil((high_box[dim] - low_box[dim]) / spacing)) + 1)
                axes_values.append(np.linspace(low_box[dim], high_box[dim], count))
            grid_u, grid_v = np.meshgrid(axes_values[0], axes_values[1], indexing='ij')
            for side in (low_box[axis], high_box[axis]):
                coords = np.empty((grid_u.size, 3))
                coords[:, axis] = side
                coords[:, spans[0]] = grid_u.ravel()
                coords[:, spans[1]] = grid_v.ravel()
                points.append(coords)
    if not points:
        return np.zeros((0, 3))
    return np.concatenate(points, axis=0)


def signed_box_distance(points, low, high):
    data = np.asarray(points, dtype=float).reshape(-1, 3)
    smallest = np.full(len(data), np.inf)
    for low_box, high_box in zip(low, high):
        outside = np.maximum(np.maximum(low_box - data, data - high_box), 0.0)
        distance = np.linalg.norm(outside, axis=1)
        inside = np.minimum(data - low_box, high_box - data).min(axis=1)
        signed = np.where(inside > 0.0, -inside, distance)
        smallest = np.minimum(smallest, signed)
    return smallest


def grid_plot(local_map, world, path):
    grid = local_map.occupancy_grid2d()
    data = grid['data']
    indices = np.argwhere(data == 100)
    figure, axis = plt.subplots(figsize=(11, 7))
    if len(indices):
        xs = grid['origin'][0] + (indices[:, 1] + 0.5) * grid['resolution']
        ys = grid['origin'][1] + (indices[:, 0] + 0.5) * grid['resolution']
        axis.scatter(xs, ys, s=3, c='darkorange', label='local map occupied')
    for low_box, high_box in zip(world.low, world.high):
        rectangle = plt.Rectangle(
            (low_box[0], low_box[1]), high_box[0] - low_box[0], high_box[1] - low_box[1],
            fill=False, edgecolor='steelblue', linewidth=0.7)
        axis.add_patch(rectangle)
    axis.set_aspect('equal')
    axis.set_xlabel('x [m]')
    axis.set_ylabel('y [m]')
    axis.set_title('Local map 2D occupancy vs static substation geometry')
    figure.tight_layout()
    figure.savefig(str(path), dpi=130)
    plt.close(figure)


def map3d_plot(points, colors, path, limit=18000):
    if len(points) > limit:
        step = max(1, len(points) // limit)
        points = points[::step]
        colors = colors[::step]
    figure = plt.figure(figsize=(11, 8))
    axis = figure.add_subplot(111, projection='3d')
    axis.scatter(points[:, 0], points[:, 1], points[:, 2],
                 c=colors.astype(float) / 255.0, s=1.5, alpha=0.5)
    axis.set_xlabel('x [m]')
    axis.set_ylabel('y [m]')
    axis.set_zlabel('z [m]')
    axis.set_title('Local map 3D occupied voxels')
    figure.tight_layout()
    figure.savefig(str(path), dpi=120)
    plt.close(figure)


def validate(local_map, label, tolerance, spacing, output_dir, integration_timings):
    world = core.World()
    points, colors = local_map.colored_points()
    local_map.ensure_index()
    low = local_map.origin
    high = local_map.origin + np.array([
        local_map.nx * local_map.resolution,
        local_map.ny * local_map.resolution,
        local_map.nz * local_map.resolution])
    samples = box_surface_samples(world.low, world.high, spacing)
    inside = np.all((samples >= low) & (samples <= high), axis=1)
    samples = samples[inside]
    if len(samples) and local_map.tree3d is not None:
        distances, _ = local_map.tree3d.query(samples)
        coverage = float(np.count_nonzero(distances <= tolerance) / len(samples))
        surface_errors = distances
    else:
        coverage = 0.0
        surface_errors = np.zeros(0)
    if len(points):
        signed = signed_box_distance(points, world.low, world.high)
        absolute = np.abs(signed)
        precision = float(np.count_nonzero(absolute <= tolerance) / len(absolute))
    else:
        absolute = np.zeros(0)
        precision = 0.0

    base_errors = []
    for x in np.linspace(low[0] + 0.6, high[0] - 0.6, 9):
        for y in np.linspace(low[1] + 0.6, high[1] - 0.6, 7):
            for yaw in (0.0, 1.57, 3.14, -1.57):
                static_clearance, _ = world.base_clearance((x, y, yaw))
                if not (0.15 <= static_clearance <= 2.5):
                    continue
                map_clearance, _ = local_map.base_clearance((x, y, yaw))
                if np.isfinite(map_clearance):
                    base_errors.append(abs(map_clearance - static_clearance))
    arm_errors = []
    import xacro
    urdf = xacro.process_file(
        str(REPO_ROOT / 'config' / 'robot.urdf.xacro')).toxml()
    robot = core.Robot(urdf)
    joints = np.array([0.0, 0.6, 1.8, 0.0, 0.9, 0.0])
    centers, radii, _ = robot.arm_spheres(joints)
    for x in np.linspace(low[0] + 0.8, high[0] - 0.8, 5):
        for y in np.linspace(low[1] + 0.8, high[1] - 0.8, 4):
            base = (x, y, 0.0)
            matrix = core.base_matrix(base)
            placed = centers @ matrix[:3, :3].T + matrix[:3, 3]
            static_clearance, _ = world.sphere_clearance(placed, radii)
            if not (0.2 <= static_clearance <= 2.5):
                continue
            map_clearance, _ = local_map.sphere_clearance(placed, radii)
            if np.isfinite(map_clearance):
                arm_errors.append(abs(map_clearance - static_clearance))

    query_start = time.monotonic()
    for _ in range(50):
        local_map.base_clearance((0.0, 0.0, 0.0))
    base_query_ms = (time.monotonic() - query_start) * 1000.0 / 50.0
    query_start = time.monotonic()
    for _ in range(50):
        local_map.sphere_clearance(centers[:5], radii[:5])
    arm_query_ms = (time.monotonic() - query_start) * 1000.0 / 50.0

    os.makedirs(output_dir, exist_ok=True)
    grid_path = Path(output_dir) / 'local_map_grid.png'
    map3d_path = Path(output_dir) / 'local_map_3d.png'
    grid_plot(local_map, world, grid_path)
    map3d_plot(points, colors, map3d_path)
    grid = local_map.occupancy_grid2d()
    report = {
        'map': label,
        'resolution': local_map.resolution,
        'voxels': int(np.count_nonzero(local_map.occupied)),
        'points': int(len(points)),
        'bounds_min': [float(value) for value in low],
        'bounds_max': [float(value) for value in high],
        'grid2d_cells': int(np.count_nonzero(grid['data'] == 100)),
        'integration': {
            'frames': len(integration_timings),
            'mean_seconds': float(np.mean(integration_timings)) if integration_timings else 0.0,
            'max_seconds': float(np.max(integration_timings)) if integration_timings else 0.0,
        },
        'static_coverage': {
            'sample_points': int(len(samples)),
            'tolerance': float(tolerance),
            'within_fraction': coverage,
            'error': summarize(surface_errors),
        },
        'map_precision': {
            'tolerance': float(tolerance),
            'within_fraction': precision,
            'abs_error': summarize(absolute),
        },
        'clearance': {
            'base': {'samples': len(base_errors), 'abs_error': summarize(base_errors)},
            'arm': {'samples': len(arm_errors), 'abs_error': summarize(arm_errors)},
        },
        'query_ms': {'base': base_query_ms, 'arm': arm_query_ms},
        'files': {
            'grid2d': str(grid_path),
            'map3d': str(map3d_path),
        },
    }
    output = Path(output_dir) / 'local_map_validation.json'
    output.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('map', nargs='?', default=None)
    parser.add_argument('--session', default=None)
    parser.add_argument('--resolution', type=float, default=0.07)
    parser.add_argument('--save-map', default=None)
    parser.add_argument('--tolerance', type=float, default=0.20)
    parser.add_argument('--spacing', type=float, default=0.30)
    parser.add_argument('--output-dir', default=None)
    arguments = parser.parse_args()
    timings = []
    if arguments.session:
        local_map, timings = build_from_session(arguments.session, arguments.resolution)
        label = arguments.session
        output_dir = arguments.output_dir or arguments.session
        if arguments.save_map:
            directory = os.path.dirname(os.path.abspath(arguments.save_map))
            if directory:
                os.makedirs(directory, exist_ok=True)
            local_map.save(arguments.save_map)
    elif arguments.map:
        local_map = LocalMap.load(arguments.map)
        label = arguments.map
        output_dir = arguments.output_dir or os.path.dirname(os.path.abspath(arguments.map))
    else:
        raise SystemExit('provide a map npz or --session path')
    validate(local_map, label, arguments.tolerance, arguments.spacing, output_dir, timings)


if __name__ == '__main__':
    main()
