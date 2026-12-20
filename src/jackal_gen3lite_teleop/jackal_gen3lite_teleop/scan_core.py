import math

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from jackal_gen3lite_teleop import whole_body_core as core

DEFAULT_YAW_COUNT = 12
DEFAULT_START_YAW = 0.0
DEFAULT_CAMERA_X = 0.35
DEFAULT_PROFILES = (
    ('low', 0.55, 25.0),
    ('mid', 0.80, 5.0),
    ('high', 1.05, -15.0),
)
COLOR_OFFSET_Y = -0.059
OPTICAL_RPY = (-math.pi / 2.0, 0.0, -math.pi / 2.0)


def optical_offset():
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler('xyz', OPTICAL_RPY).as_matrix()
    pose[:3, 3] = (0.0, COLOR_OFFSET_Y, 0.0)
    return pose


def look_pose(position, yaw, tilt_down):
    forward = np.array([
        math.cos(yaw) * math.cos(tilt_down),
        math.sin(yaw) * math.cos(tilt_down),
        -math.sin(tilt_down),
    ])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.cross(forward, right)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack([right, down, forward])
    pose[:3, 3] = position
    return pose


def target_arm_pose(position, yaw, tilt_down):
    return look_pose(position, yaw, tilt_down) @ np.linalg.inv(optical_offset())


def build_scan_plan(yaw_count=DEFAULT_YAW_COUNT, start_yaw=DEFAULT_START_YAW,
                    camera_x=DEFAULT_CAMERA_X, profiles=DEFAULT_PROFILES):
    plan = []
    for index in range(int(yaw_count)):
        yaw = core.wrap(float(start_yaw) + 2.0 * math.pi * index / int(yaw_count))
        views = []
        for name, height, tilt_degrees in profiles:
            tilt_down = math.radians(float(tilt_degrees))
            position = (float(camera_x), 0.0, float(height))
            views.append({
                'name': name,
                'height': float(height),
                'tilt_down': tilt_down,
                'position': position,
                'arm_target': target_arm_pose(position, 0.0, tilt_down),
            })
        plan.append({'yaw': yaw, 'views': views})
    return plan


def solve_arm_poses(robot, plan, seed=None):
    seeds = [
        np.array([0.0, 0.6, 1.8, 0.0, 0.9, 0.0]),
        np.array([0.5, 0.3, 2.3, 0.2, 0.5, 0.0]),
        np.array([0.1, 0.4, 1.7, 1.2, 0.4, -1.3]),
        np.array([0.1, -0.4, -0.2, 1.5, 1.1, -1.5]),
    ]
    if seed is not None:
        seeds.insert(0, np.array(seed, dtype=float))
    solved = []
    for stop in plan:
        last = seed
        views = []
        for view in stop['views']:
            solution = None
            for candidate in ([last] if last is not None else []) + seeds:
                solution = robot.ik(view['arm_target'], candidate, 80)
                if solution is not None:
                    break
            if solution is None:
                return None
            last = solution
            views.append(dict(view, joints=solution))
        solved.append({'yaw': stop['yaw'], 'views': views})
    return solved


def unproject(depth, intrinsic):
    matrix = np.asarray(intrinsic, dtype=float).reshape(3, 3)
    valid = np.isfinite(depth) & (depth > 0.0)
    rows, columns = np.nonzero(valid)
    z = depth[rows, columns].astype(float)
    x = (columns - matrix[0, 2]) * z / matrix[0, 0]
    y = (rows - matrix[1, 2]) * z / matrix[1, 1]
    return np.column_stack([x, y, z]), rows, columns


def transform_points(points, pose):
    return points @ pose[:3, :3].T + pose[:3, 3]


def voxel_downsample_indices(points, voxel):
    if len(points) == 0:
        return np.zeros(0, dtype=int)
    keys = np.floor(points / float(voxel)).astype(np.int64)
    _, index = np.unique(keys, axis=0, return_index=True)
    return index


def voxel_downsample(points, voxel):
    if len(points) == 0:
        return points
    return points[voxel_downsample_indices(points, voxel)]


def overlap_fraction(points_a, points_b, radius=0.1, voxel=0.05):
    if len(points_a) == 0 or len(points_b) == 0:
        return 0.0
    a = voxel_downsample(np.asarray(points_a, dtype=float), voxel)
    b = voxel_downsample(np.asarray(points_b, dtype=float), voxel)
    tree = cKDTree(b)
    distances, _ = tree.query(a, k=1, distance_upper_bound=float(radius))
    return float(np.count_nonzero(np.isfinite(distances)) / len(a))
