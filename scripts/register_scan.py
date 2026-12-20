#!/usr/bin/env python3
import argparse
import json
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / 'src' / 'jackal_gen3lite_teleop'))
from jackal_gen3lite_teleop import scan_core
from jackal_gen3lite_teleop import scan_registration as registration


def latest_session():
    root = REPO_ROOT / 'data' / 'scan'
    sessions = sorted(path for path in root.iterdir() if path.is_dir()) if root.exists() else []
    if not sessions:
        raise SystemExit('no scan session found under %s' % root)
    return sessions[-1]


def build_pairs(records):
    stops = sorted({record['stop'] for record in records})
    views_by_stop = {
        stop: sorted([record for record in records if record['stop'] == stop],
                     key=lambda record: record['index'])
        for stop in stops
    }
    pairs = []
    for stop_index, stop in enumerate(stops):
        views = views_by_stop[stop]
        for view_index, view in enumerate(views):
            if view_index + 1 < len(views):
                pairs.append(('vertical', view, views[view_index + 1]))
            if len(stops) > 1:
                next_stop = stops[(stop_index + 1) % len(stops)]
                next_views = views_by_stop[next_stop]
                if view_index < len(next_views):
                    pairs.append(('yaw', view, next_views[view_index]))
    return pairs


def summarize(values):
    if not values:
        return {}
    return {'mean': float(np.mean(values)), 'min': float(np.min(values)),
            'max': float(np.max(values))}


def build_cloud(session, record, voxel, max_points):
    depth = np.load(str(session / record['depth']))
    intrinsic = np.asarray(record['intrinsics'], dtype=float).reshape(3, 3)
    points, _, _ = scan_core.unproject(depth, intrinsic)
    if len(points):
        keep = (points[:, 2] >= 0.3) & (points[:, 2] <= 8.0)
        points = points[keep]
    pose = np.asarray(record['camera_pose'], dtype=float)
    world = scan_core.transform_points(points, pose)
    cloud = scan_core.voxel_downsample(world, voxel)
    if max_points > 0 and len(cloud) > max_points:
        step = max(1, len(cloud) // max_points)
        cloud = cloud[::step][:max_points]
    return cloud


def refine(session, voxel, max_points, max_distance, iterations,
           translation, rotation_degrees, limit_pairs):
    poses_path = session / 'poses.json'
    if not poses_path.exists():
        raise SystemExit('poses.json not found in %s' % session)
    records = json.loads(poses_path.read_text())
    records.sort(key=lambda record: record['index'])
    clouds = [build_cloud(session, record, voxel, max_points) for record in records]
    normals = [registration.estimate_normals(cloud) for cloud in clouds]
    pairs = build_pairs(records)
    if limit_pairs and limit_pairs > 0:
        pairs = pairs[:limit_pairs]
    generator = np.random.default_rng(0)
    results = []
    for kind, first, second in pairs:
        source = clouds[first['index']]
        target = clouds[second['index']]
        initial = registration.random_perturbation(
            generator, translation, rotation_degrees)
        initial_rmse, _ = registration.alignment_rmse(
            source, target, initial, max_distance)
        initial_translation, initial_rotation = registration.transform_error(initial)
        transform, stats = registration.icp_point_to_plane(
            source, target, normals[second['index']], initial, iterations, max_distance)
        final_translation, final_rotation = registration.transform_error(transform)
        results.append({
            'type': kind,
            'a': first['index'],
            'b': second['index'],
            'initial': {
                'rmse': initial_rmse,
                'translation_error': initial_translation,
                'rotation_error_deg': initial_rotation,
            },
            'final': {
                'rmse': stats['rmse'],
                'translation_error': final_translation,
                'rotation_error_deg': final_rotation,
                'inlier_ratio': stats['inlier_ratio'],
                'iterations': stats['iterations'],
                'converged': stats['converged'],
            },
        })
        print('%s %d-%d: rmse %.4f -> %.4f  err t %.4f m  r %.3f deg  inliers %.2f' % (
            kind, first['index'], second['index'], initial_rmse, stats['rmse'],
            final_translation, final_rotation, stats['inlier_ratio']))
    report = {'pairs': results}
    for kind in ('yaw', 'vertical'):
        subset = [item for item in results if item['type'] == kind]
        report[kind] = {
            'initial_rmse': summarize([item['initial']['rmse'] for item in subset]),
            'final_rmse': summarize([item['final']['rmse'] for item in subset]),
            'initial_translation_error': summarize(
                [item['initial']['translation_error'] for item in subset]),
            'final_translation_error': summarize(
                [item['final']['translation_error'] for item in subset]),
            'initial_rotation_error_deg': summarize(
                [item['initial']['rotation_error_deg'] for item in subset]),
            'final_rotation_error_deg': summarize(
                [item['final']['rotation_error_deg'] for item in subset]),
            'final_inlier_ratio': summarize(
                [item['final']['inlier_ratio'] for item in subset]),
            'converged': int(sum(1 for item in subset if item['final']['converged'])),
        }
    report['settings'] = {
        'voxel': voxel,
        'max_points': max_points,
        'max_distance': max_distance,
        'iterations': iterations,
        'perturbation_translation': translation,
        'perturbation_rotation_deg': rotation_degrees,
    }
    output = session / 'registration.json'
    output.write_text(json.dumps(report, indent=2))
    summary = {kind: report[kind] for kind in ('yaw', 'vertical') if report[kind]}
    print(json.dumps(summary, indent=2))
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('session', nargs='?', default=None)
    parser.add_argument('--voxel', type=float, default=0.08)
    parser.add_argument('--max-points', type=int, default=4000)
    parser.add_argument('--max-distance', type=float, default=0.3)
    parser.add_argument('--iterations', type=int, default=20)
    parser.add_argument('--perturbation-translation', type=float, default=0.02)
    parser.add_argument('--perturbation-rotation-deg', type=float, default=1.0)
    parser.add_argument('--limit-pairs', type=int, default=0)
    arguments = parser.parse_args()
    session = Path(arguments.session).expanduser() if arguments.session else latest_session()
    refine(session, arguments.voxel, arguments.max_points, arguments.max_distance,
           arguments.iterations, arguments.perturbation_translation,
           arguments.perturbation_rotation_deg, arguments.limit_pairs)


if __name__ == '__main__':
    main()
