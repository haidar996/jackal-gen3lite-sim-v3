#!/usr/bin/env python3
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / 'src' / 'jackal_gen3lite_teleop'))
from jackal_gen3lite_teleop import scan_fusion


def latest_session():
    root = REPO_ROOT / 'data' / 'scan'
    sessions = sorted(path for path in root.iterdir() if path.is_dir()) if root.exists() else []
    if not sessions:
        raise SystemExit('no scan session found under %s' % root)
    return sessions[-1]


def load_views(session):
    records = json.loads((session / 'poses.json').read_text())
    records.sort(key=lambda record: record['index'])
    views = []
    for record in records:
        depth = np.load(str(session / record['depth']))
        image = cv2.imread(str(session / record['rgb']))
        if image is None:
            raise SystemExit('missing RGB frame %s' % record['rgb'])
        rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        intrinsic = np.asarray(record['intrinsics'], dtype=float).reshape(3, 3)
        pose = np.asarray(record['camera_pose'], dtype=float)
        views.append((depth.astype(np.float32), intrinsic, pose, rgb, record))
    return views


def fuse(session, raw_voxel, tsdf_voxel, truncation, padding, min_depth, max_depth):
    views = load_views(session)
    raw_points = []
    raw_colors = []
    for depth, intrinsic, pose, rgb, record in views:
        points, colors = scan_fusion.build_view_cloud(
            depth, intrinsic, pose, rgb, raw_voxel, min_depth, max_depth)
        raw_points.append(points)
        raw_colors.append(colors)
    points = np.concatenate(raw_points, axis=0)
    colors = np.concatenate(raw_colors, axis=0)
    low, high = scan_fusion.bounds_from_points(points, padding)
    raw_npz = session / 'cloud_raw.npz'
    np.savez_compressed(str(raw_npz), points=points.astype(np.float32),
                        colors=colors.astype(np.uint8))
    raw_ply = session / 'cloud_raw.ply'
    scan_fusion.write_ply(str(raw_ply), points, colors)
    started = time.monotonic()
    surface_points, surface_colors, info = scan_fusion.fuse_tsdf(
        [(depth, intrinsic, pose, rgb) for depth, intrinsic, pose, rgb, _ in views],
        low, high, tsdf_voxel, truncation, min_depth, max_depth)
    elapsed = time.monotonic() - started
    fused_npz = session / 'cloud_tsdf.npz'
    np.savez_compressed(str(fused_npz), points=surface_points.astype(np.float32),
                        colors=surface_colors.astype(np.uint8))
    fused_ply = session / 'cloud_tsdf.ply'
    scan_fusion.write_ply(str(fused_ply), surface_points, surface_colors)
    fused_to_raw = scan_fusion.chamfer_summary(surface_points, points, max_distance=0.5)
    raw_to_fused = scan_fusion.chamfer_summary(points, surface_points, max_distance=0.5)
    report = {
        'session': str(session),
        'views': len(views),
        'raw_points': int(len(points)),
        'raw_voxel': float(raw_voxel),
        'files': {
            'raw_npz': raw_npz.name,
            'raw_ply': raw_ply.name,
            'tsdf_npz': fused_npz.name,
            'tsdf_ply': fused_ply.name,
        },
        'tsdf': info,
        'fusion_seconds': float(elapsed),
        'fused_to_raw': fused_to_raw,
        'raw_to_fused': raw_to_fused,
    }
    output = session / 'fusion.json'
    output.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('session', nargs='?', default=None)
    parser.add_argument('--raw-voxel', type=float, default=0.05)
    parser.add_argument('--tsdf-voxel', type=float, default=0.10)
    parser.add_argument('--truncation', type=float, default=0.15)
    parser.add_argument('--padding', type=float, default=0.10)
    parser.add_argument('--min-depth', type=float, default=0.3)
    parser.add_argument('--max-depth', type=float, default=8.0)
    arguments = parser.parse_args()
    session = Path(arguments.session).expanduser() if arguments.session else latest_session()
    fuse(session, arguments.raw_voxel, arguments.tsdf_voxel, arguments.truncation,
         arguments.padding, arguments.min_depth, arguments.max_depth)


if __name__ == '__main__':
    main()
