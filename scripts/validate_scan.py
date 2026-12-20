#!/usr/bin/env python3
import argparse
import json
import sys
from pathlib import Path

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / 'src' / 'jackal_gen3lite_teleop'))
from jackal_gen3lite_teleop import scan_core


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


def contact_sheet(session, views_by_stop):
    stops = sorted(views_by_stop)
    rows = max(len(views_by_stop[stop]) for stop in stops)
    columns = len(stops)
    cell_width, cell_height = 180, 135
    sheet = np.zeros((rows * cell_height, columns * cell_width, 3), dtype=np.uint8)
    for column, stop in enumerate(stops):
        for row, record in enumerate(views_by_stop[stop]):
            image = cv2.imread(str(session / record['rgb']))
            if image is None:
                continue
            image = cv2.resize(image, (cell_width, cell_height))
            label = 's%d %s' % (stop, record['profile'])
            cv2.putText(image, label, (4, 14), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, (0, 255, 255), 1, cv2.LINE_AA)
            sheet[row * cell_height:(row + 1) * cell_height,
                  column * cell_width:(column + 1) * cell_width] = image
    path = session / 'contact.png'
    cv2.imwrite(str(path), sheet)
    return path


def summarize(values):
    if not values:
        return {}
    return {'mean': float(np.mean(values)), 'min': float(np.min(values)),
            'max': float(np.max(values))}


def coverage_plot(session, points, records, limit):
    if len(points) > limit:
        step = max(1, len(points) // limit)
        shown = points[::step]
    else:
        shown = points
    figure, axis = plt.subplots(figsize=(10, 8))
    scatter = axis.scatter(shown[:, 0], shown[:, 1], c=shown[:, 2],
                           cmap='viridis', s=0.5)
    for record in records:
        pose = np.asarray(record['camera_pose'], dtype=float)
        position = pose[:3, 3]
        forward = pose[:3, 2]
        axis.arrow(position[0], position[1], 0.15 * forward[0], 0.15 * forward[1],
                   color='red', width=0.01, length_includes_head=True, alpha=0.7)
        axis.plot(position[0], position[1], 'ro', markersize=2)
    axis.set_aspect('equal')
    axis.set_xlabel('x [m]')
    axis.set_ylabel('y [m]')
    axis.set_title('Scan coverage (top view, colour = height)')
    figure.colorbar(scatter, ax=axis, label='z [m]')
    path = session / 'coverage.png'
    figure.tight_layout()
    figure.savefig(str(path), dpi=130)
    plt.close(figure)
    return path


def sift_features(image):
    detector = cv2.SIFT_create()
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    return detector.detectAndCompute(gray, None)


def feature_overlap(features_a, features_b, ratio):
    keypoints_a, descriptors_a = features_a
    keypoints_b, descriptors_b = features_b
    result = {'keypoints_a': 0 if keypoints_a is None else len(keypoints_a),
              'keypoints_b': 0 if keypoints_b is None else len(keypoints_b),
              'matches': 0, 'inliers': 0, 'inlier_ratio': 0.0}
    if descriptors_a is None or descriptors_b is None:
        return result
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    candidates = matcher.knnMatch(descriptors_a, descriptors_b, k=2)
    good = []
    for pair in candidates:
        if len(pair) < 2:
            continue
        first, second = pair
        if first.distance < ratio * second.distance:
            good.append(first)
    result['matches'] = len(good)
    if len(good) >= 4:
        points_a = np.float32([keypoints_a[match.queryIdx].pt for match in good])
        points_b = np.float32([keypoints_b[match.trainIdx].pt for match in good])
        homography, mask = cv2.findHomography(points_a, points_b, cv2.RANSAC, 3.0)
        if mask is not None:
            result['inliers'] = int(np.count_nonzero(mask))
    result['inlier_ratio'] = float(result['inliers'] / max(result['matches'], 1))
    return result


def validate(session, voxel, radius, coverage_voxel, ratio, skip_features, limit):
    poses_path = session / 'poses.json'
    if not poses_path.exists():
        raise SystemExit('poses.json not found in %s' % session)
    records = json.loads(poses_path.read_text())
    records.sort(key=lambda record: record['index'])
    stops = sorted({record['stop'] for record in records})
    views_by_stop = {
        stop: sorted([record for record in records if record['stop'] == stop],
                     key=lambda record: record['index'])
        for stop in stops
    }
    contact_path = contact_sheet(session, views_by_stop)
    pairs = build_pairs(records)
    clouds = []
    images = []
    depth_ratios = []
    for record in records:
        image = cv2.imread(str(session / record['rgb']))
        depth = np.load(str(session / record['depth']))
        if image is None:
            raise SystemExit('missing RGB frame %s' % record['rgb'])
        images.append(image)
        valid = np.isfinite(depth) & (depth > 0.0)
        in_range = valid & (depth >= 0.3) & (depth <= 8.0)
        depth_ratios.append(float(np.count_nonzero(in_range) / max(depth.size, 1)))
        intrinsic = np.asarray(record['intrinsics'], dtype=float).reshape(3, 3)
        points, _, _ = scan_core.unproject(depth, intrinsic)
        keep = (points[:, 2] >= 0.3) & (points[:, 2] <= 8.0) if len(points) else np.zeros(0, bool)
        points = points[keep]
        pose = np.asarray(record['camera_pose'], dtype=float)
        world_points = scan_core.transform_points(points, pose)
        index_keep = scan_core.voxel_downsample_indices(world_points, voxel)
        clouds.append(world_points[index_keep])

    features = [] if skip_features else [sift_features(image) for image in images]
    cloud_pairs = []
    feature_pairs = []
    for kind, first, second in pairs:
        a = scan_core.overlap_fraction(
            clouds[first['index']], clouds[second['index']], radius, voxel)
        b = scan_core.overlap_fraction(
            clouds[second['index']], clouds[first['index']], radius, voxel)
        cloud_pairs.append({
            'type': kind,
            'a': first['index'],
            'b': second['index'],
            'overlap': 0.5 * (a + b),
        })
        if not skip_features:
            feature = feature_overlap(
                features[first['index']], features[second['index']], ratio)
            feature.update({'type': kind, 'a': first['index'], 'b': second['index']})
            feature_pairs.append(feature)

    coverage_report = {}
    if clouds:
        points = np.concatenate(clouds, axis=0)
        coverage_plot(session, points, records, limit)
        keys = np.floor(points / float(coverage_voxel)).astype(np.int64)
        occupied = np.unique(keys, axis=0)
        coverage_report = {
            'voxel_size': float(coverage_voxel),
            'occupied_voxels': int(len(occupied)),
            'points': int(len(points)),
            'bounds_min': [float(value) for value in points.min(axis=0)],
            'bounds_max': [float(value) for value in points.max(axis=0)],
        }

    cloud_report = {'pairs': cloud_pairs}
    for kind in ('yaw', 'vertical'):
        cloud_report[kind] = summarize(
            [pair['overlap'] for pair in cloud_pairs if pair['type'] == kind])
    feature_report = {'pairs': feature_pairs}
    for kind in ('yaw', 'vertical'):
        subset = [pair for pair in feature_pairs if pair['type'] == kind]
        feature_report[kind] = {
            'inlier_ratio': summarize([pair['inlier_ratio'] for pair in subset]),
            'matches': summarize([pair['matches'] for pair in subset]),
            'inliers': summarize([pair['inliers'] for pair in subset]),
        }

    base = np.asarray([record['base'] for record in records], dtype=float)
    validation = {
        'session': str(session),
        'views': len(records),
        'yaw_stops': len(stops),
        'valid_depth_ratio': summarize(depth_ratios),
        'max_base_drift': float(np.max(np.hypot(
            base[:, 0] - base[0, 0], base[:, 1] - base[0, 1]))) if len(base) else 0.0,
        'cloud_overlap': cloud_report,
        'visual_overlap': feature_report,
        'coverage': coverage_report,
        'files': {'contact_sheet': contact_path.name, 'coverage_plot': 'coverage.png'},
    }
    output = session / 'validation.json'
    output.write_text(json.dumps(validation, indent=2))
    summary = {key: validation[key] for key in (
        'session', 'views', 'yaw_stops', 'valid_depth_ratio', 'max_base_drift', 'coverage')}
    summary['cloud_overlap'] = {key: cloud_report.get(key) for key in ('yaw', 'vertical')}
    summary['visual_overlap'] = {key: feature_report.get(key) for key in ('yaw', 'vertical')}
    print(json.dumps(summary, indent=2))
    return validation


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('session', nargs='?', default=None)
    parser.add_argument('--voxel', type=float, default=0.05)
    parser.add_argument('--radius', type=float, default=0.12)
    parser.add_argument('--coverage-voxel', type=float, default=0.10)
    parser.add_argument('--ratio', type=float, default=0.75)
    parser.add_argument('--skip-features', action='store_true')
    parser.add_argument('--max-plot-points', type=int, default=60000)
    arguments = parser.parse_args()
    session = Path(arguments.session).expanduser() if arguments.session else latest_session()
    validate(session, arguments.voxel, arguments.radius, arguments.coverage_voxel,
             arguments.ratio, arguments.skip_features, arguments.max_plot_points)


if __name__ == '__main__':
    main()
