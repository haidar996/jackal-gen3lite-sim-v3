import numpy as np

from jackal_gen3lite_teleop import scan_core


def write_ply(path, points, colors):
    points = np.asarray(points, dtype=np.float32)
    colors = np.clip(np.asarray(colors), 0, 255).astype(np.uint8)
    count = len(points)
    header = (
        'ply\n'
        'format binary_little_endian 1.0\n'
        'element vertex %d\n'
        'property float x\n'
        'property float y\n'
        'property float z\n'
        'property uchar red\n'
        'property uchar green\n'
        'property uchar blue\n'
        'end_header\n' % count
    ).encode('ascii')
    dtype = np.dtype([
        ('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
        ('red', 'u1'), ('green', 'u1'), ('blue', 'u1'),
    ])
    records = np.empty(count, dtype=dtype)
    records['x'] = points[:, 0]
    records['y'] = points[:, 1]
    records['z'] = points[:, 2]
    records['red'] = colors[:, 0]
    records['green'] = colors[:, 1]
    records['blue'] = colors[:, 2]
    with open(path, 'wb') as handle:
        handle.write(header)
        handle.write(records.tobytes())


def bounds_from_points(points, padding):
    low = np.asarray(points, dtype=float).min(axis=0) - float(padding)
    high = np.asarray(points, dtype=float).max(axis=0) + float(padding)
    return low, high


def fuse_tsdf(views, bounds_min, bounds_max, voxel_size, truncation,
              min_depth=0.3, max_depth=8.0):
    low = np.asarray(bounds_min, dtype=float)
    high = np.asarray(bounds_max, dtype=float)
    size = np.maximum(np.ceil((high - low) / float(voxel_size)).astype(int), 1)
    axes = [low[dim] + np.arange(size[dim]) * float(voxel_size) for dim in range(3)]
    grid = np.meshgrid(*axes, indexing='ij')
    centers = np.column_stack([component.ravel() for component in grid]).astype(np.float32)
    tsdf = np.zeros(len(centers), dtype=np.float32)
    weights = np.zeros(len(centers), dtype=np.float32)
    color_sum = np.zeros((len(centers), 3), dtype=np.float32)
    for depth, intrinsic, camera_pose, rgb in views:
        rotation = np.asarray(camera_pose[:3, :3], dtype=np.float32)
        translation = np.asarray(camera_pose[:3, 3], dtype=np.float32)
        camera = (centers - translation) @ rotation
        z = camera[:, 2]
        forward = z > float(min_depth)
        if not np.any(forward):
            continue
        indices = np.nonzero(forward)[0]
        points = camera[indices]
        depth_z = points[:, 2]
        u = np.rint(intrinsic[0, 0] * points[:, 0] / depth_z + intrinsic[0, 2]).astype(np.int32)
        v = np.rint(intrinsic[1, 1] * points[:, 1] / depth_z + intrinsic[1, 2]).astype(np.int32)
        inside = ((u >= 0) & (u < depth.shape[1]) &
                  (v >= 0) & (v < depth.shape[0]))
        indices = indices[inside]
        u = u[inside]
        v = v[inside]
        depth_z = depth_z[inside]
        measured = depth[v, u].astype(np.float32)
        valid = np.isfinite(measured) & (measured >= min_depth) & (measured <= max_depth)
        signed = measured - depth_z
        keep = valid & (np.abs(signed) <= float(truncation))
        if not np.any(keep):
            continue
        target = indices[keep]
        update = signed[keep]
        old_weight = weights[target]
        tsdf[target] = (tsdf[target] * old_weight + update) / (old_weight + 1.0)
        weights[target] = old_weight + 1.0
        color_sum[target] += rgb[v[keep], u[keep]].astype(np.float32)
    shape = tuple(int(value) for value in size)
    tsdf_grid = tsdf.reshape(shape)
    weight_grid = weights.reshape(shape)
    colors_grid = color_sum.reshape(shape + (3,)) / np.maximum(
        weight_grid[..., None], 1.0)
    mins = low.astype(float)
    points_list = []
    colors_list = []
    for axis in range(3):
        slice_a = [slice(None)] * 3
        slice_b = [slice(None)] * 3
        slice_a[axis] = slice(0, -1)
        slice_b[axis] = slice(1, None)
        a = tsdf_grid[tuple(slice_a)]
        b = tsdf_grid[tuple(slice_b)]
        weight_a = weight_grid[tuple(slice_a)]
        weight_b = weight_grid[tuple(slice_b)]
        color_a = colors_grid[tuple(slice_a)]
        color_b = colors_grid[tuple(slice_b)]
        mask = (weight_a > 0) & (weight_b > 0) & ((a > 0) != (b > 0))
        index = np.nonzero(mask)
        if len(index[0]) == 0:
            continue
        first = a[index]
        second = b[index]
        fraction = first / (first - second)
        coords = np.empty((len(fraction), 3), dtype=float)
        for dim in range(3):
            coords[:, dim] = mins[dim] + index[dim] * float(voxel_size)
        coords[:, axis] += fraction * float(voxel_size)
        colors = 0.5 * (color_a[index] + color_b[index])
        points_list.append(coords)
        colors_list.append(np.clip(colors, 0, 255).astype(np.uint8))
    if points_list:
        surface_points = np.concatenate(points_list, axis=0)
        surface_colors = np.concatenate(colors_list, axis=0)
    else:
        surface_points = np.zeros((0, 3), dtype=float)
        surface_colors = np.zeros((0, 3), dtype=np.uint8)
    surface_index = scan_core.voxel_downsample_indices(surface_points, float(voxel_size) * 0.5)
    surface_points = surface_points[surface_index]
    surface_colors = surface_colors[surface_index]
    info = {
        'voxel_size': float(voxel_size),
        'truncation': float(truncation),
        'grid_size': [int(value) for value in size],
        'bounds_min': [float(value) for value in low],
        'bounds_max': [float(value) for value in high],
        'observed_voxels': int(np.count_nonzero(weights)),
        'surface_points': int(len(surface_points)),
    }
    return surface_points, surface_colors, info


def build_view_cloud(depth, intrinsic, camera_pose, rgb, voxel,
                     min_depth=0.3, max_depth=8.0):
    points, rows, columns = scan_core.unproject(depth, intrinsic)
    keep = ((points[:, 2] >= min_depth) & (points[:, 2] <= max_depth)
            if len(points) else np.zeros(0, dtype=bool))
    points = points[keep]
    rows = rows[keep]
    columns = columns[keep]
    colors = rgb[rows, columns] if len(points) else np.zeros((0, 3), dtype=np.uint8)
    world = scan_core.transform_points(points, camera_pose)
    index = scan_core.voxel_downsample_indices(world, voxel)
    return world[index], colors[index]


def chamfer_summary(source, target, max_distance=1.0):
    from scipy.spatial import cKDTree
    if len(source) == 0 or len(target) == 0:
        return {}
    tree = cKDTree(target)
    distances, _ = tree.query(source, k=1, distance_upper_bound=float(max_distance))
    valid = np.isfinite(distances)
    if not np.any(valid):
        return {}
    values = distances[valid]
    return {
        'mean': float(np.mean(values)),
        'median': float(np.median(values)),
        'p95': float(np.percentile(values, 95)),
        'coverage': float(np.count_nonzero(valid) / len(source)),
    }
