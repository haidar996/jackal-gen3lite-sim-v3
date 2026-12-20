import math

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def alignment_rmse(source, target, transform, max_distance):
    matrix = np.asarray(transform, dtype=float)
    moved = source @ matrix[:3, :3].T + matrix[:3, 3]
    tree = cKDTree(target)
    distances, _ = tree.query(moved, k=1, distance_upper_bound=float(max_distance))
    valid = np.isfinite(distances)
    if not np.any(valid):
        return math.inf, 0.0
    rmse = float(np.sqrt(np.mean(distances[valid] ** 2)))
    return rmse, float(np.count_nonzero(valid) / len(moved))


def transform_error(transform):
    matrix = np.asarray(transform, dtype=float)
    translation = float(np.linalg.norm(matrix[:3, 3]))
    rotation = float(np.linalg.norm(
        Rotation.from_matrix(matrix[:3, :3]).as_rotvec()) * 180.0 / math.pi)
    return translation, rotation


def icp_point_to_point(source, target, initial=None, max_iterations=20,
                       max_distance=0.3, tolerance=1e-5):
    transform = np.eye(4) if initial is None else np.array(initial, dtype=float)
    tree = cKDTree(target)
    previous = math.inf
    converged = False
    iterations = 0
    inlier_ratio = 0.0
    rmse = math.inf
    for iterations in range(1, int(max_iterations) + 1):
        moved = source @ transform[:3, :3].T + transform[:3, 3]
        distances, indices = tree.query(
            moved, k=1, distance_upper_bound=float(max_distance))
        valid = np.isfinite(distances)
        if np.count_nonzero(valid) < 10:
            iterations -= 1
            break
        matched_source = moved[valid]
        matched_target = target[indices[valid]]
        source_center = matched_source.mean(axis=0)
        target_center = matched_target.mean(axis=0)
        covariance = (matched_source - source_center).T @ (
            matched_target - target_center)
        left, _, right = np.linalg.svd(covariance)
        rotation = right.T @ left.T
        if np.linalg.det(rotation) < 0.0:
            right[-1, :] *= -1.0
            rotation = right.T @ left.T
        translation = target_center - rotation @ source_center
        delta = np.eye(4)
        delta[:3, :3] = rotation
        delta[:3, 3] = translation
        transform = delta @ transform
        rmse = float(np.sqrt(np.mean(distances[valid] ** 2)))
        inlier_ratio = float(np.count_nonzero(valid) / len(moved))
        if abs(previous - rmse) < tolerance:
            converged = True
            break
        previous = rmse
    return transform, {
        'rmse': rmse,
        'inlier_ratio': inlier_ratio,
        'iterations': iterations,
        'converged': converged,
    }


def estimate_normals(points, neighbors=12):
    if len(points) < neighbors + 1:
        return np.tile([0.0, 0.0, 1.0], (len(points), 1))
    tree = cKDTree(points)
    _, indices = tree.query(points, k=neighbors)
    patches = points[indices]
    centered = patches - patches.mean(axis=1, keepdims=True)
    covariance = np.einsum('nki,nkj->nij', centered, centered) / float(neighbors)
    _, vectors = np.linalg.eigh(covariance)
    return vectors[:, :, 0]


def icp_point_to_plane(source, target, normals, initial=None, max_iterations=30,
                       max_distance=0.3, tolerance=1e-5,
                       max_step_translation=0.02, max_step_rotation=0.02):
    transform = np.eye(4) if initial is None else np.array(initial, dtype=float)
    tree = cKDTree(target)
    previous = math.inf
    converged = False
    iterations = 0
    inlier_ratio = 0.0
    rmse = alignment_rmse(source, target, transform, max_distance)[0]
    for iterations in range(1, int(max_iterations) + 1):
        moved = source @ transform[:3, :3].T + transform[:3, 3]
        distances, indices = tree.query(
            moved, k=1, distance_upper_bound=float(max_distance))
        valid = np.isfinite(distances)
        if np.count_nonzero(valid) < 10:
            iterations -= 1
            break
        points = moved[valid]
        matched = target[indices[valid]]
        normal_rows = normals[indices[valid]]
        residual = np.einsum('ij,ij->i', points - matched, normal_rows)
        jacobian = np.hstack([normal_rows, np.cross(points, normal_rows)])
        damping = 0.005 * max(len(points), 1)
        hessian = jacobian.T @ jacobian + damping * np.eye(6)
        gradient = -jacobian.T @ residual
        delta = np.linalg.solve(hessian, gradient)
        translation_norm = np.linalg.norm(delta[:3])
        rotation_norm = np.linalg.norm(delta[3:])
        if translation_norm > max_step_translation:
            delta[:3] *= max_step_translation / translation_norm
        if rotation_norm > max_step_rotation:
            delta[3:] *= max_step_rotation / rotation_norm
        delta_rotation = Rotation.from_rotvec(delta[3:]).as_matrix()
        delta_transform = np.eye(4)
        delta_transform[:3, :3] = delta_rotation
        delta_transform[:3, 3] = delta[:3]
        candidate = delta_transform @ transform
        candidate_rmse = alignment_rmse(source, target, candidate, max_distance)[0]
        if not math.isfinite(candidate_rmse) or candidate_rmse > rmse + 1e-6:
            converged = True
            break
        transform = candidate
        rmse = candidate_rmse
        inlier_ratio = float(np.count_nonzero(valid) / len(moved))
        if np.linalg.norm(delta[:3]) < tolerance and np.linalg.norm(delta[3:]) < tolerance:
            converged = True
            break
        if abs(previous - rmse) < tolerance:
            converged = True
            break
        previous = rmse
    final_rmse, final_inliers = alignment_rmse(source, target, transform, max_distance)
    return transform, {
        'rmse': final_rmse,
        'inlier_ratio': final_inliers,
        'iterations': iterations,
        'converged': converged,
    }


def random_perturbation(generator, translation, rotation_degrees):
    transform = np.eye(4)
    if translation > 0.0:
        transform[:3, 3] = generator.uniform(-translation, translation, 3)
    if rotation_degrees > 0.0:
        axis = generator.normal(size=3)
        axis /= np.linalg.norm(axis)
        angle = math.radians(rotation_degrees)
        transform[:3, :3] = Rotation.from_rotvec(axis * angle).as_matrix()
    return transform
