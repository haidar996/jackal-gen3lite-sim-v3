import math

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

from jackal_gen3lite_teleop import scan_core
from jackal_gen3lite_teleop import whole_body_core as core


class LocalMap:
    def __init__(self, resolution=0.07, size_x=12.0, size_y=8.0,
                 z_min=0.05, z_max=2.5, min_range=0.3, max_range=8.0,
                 robot_padding=0.05, floor_height=0.0, floor_margin=0.05,
                 pixel_stride=2):
        self.resolution = float(resolution)
        self.size_x = float(size_x)
        self.size_y = float(size_y)
        self.z_min = float(z_min)
        self.z_max = float(z_max)
        self.pixel_stride = max(1, int(pixel_stride))
        self.nx = max(1, int(round(self.size_x / self.resolution)))
        self.ny = max(1, int(round(self.size_y / self.resolution)))
        self.nz = max(1, int(round((self.z_max - self.z_min) / self.resolution)))
        self.shape = (self.nx, self.ny, self.nz)
        self.origin = np.array([-self.size_x / 2.0, -self.size_y / 2.0, self.z_min])
        self.min_range = float(min_range)
        self.max_range = float(max_range)
        self.robot_padding = float(robot_padding)
        self.floor_cutoff = float(floor_height) + float(floor_margin)
        self.counts = np.zeros(self.shape, dtype=np.int32)
        self.color_sum = np.zeros(self.shape + (3,), dtype=np.float32)
        self.occupied = np.zeros(self.shape, dtype=bool)
        self.clearance = np.zeros(self.shape, dtype=np.float32)
        self.clearance2d = np.zeros((self.nx, self.ny), dtype=np.float32)
        self.occupied2d = np.zeros((self.nx, self.ny), dtype=bool)
        self.tree3d = None
        self.tree2d = None
        self.dirty = True

    def recenter(self, x, y):
        ox = round((float(x) - self.size_x / 2.0) / self.resolution) * self.resolution
        oy = round((float(y) - self.size_y / 2.0) / self.resolution) * self.resolution
        dx = int(round((ox - self.origin[0]) / self.resolution))
        dy = int(round((oy - self.origin[1]) / self.resolution))
        if dx == 0 and dy == 0:
            return False
        if abs(dx) >= self.nx or abs(dy) >= self.ny:
            self.counts.fill(0)
            self.color_sum.fill(0)
        else:
            new_counts = np.zeros_like(self.counts)
            new_color = np.zeros_like(self.color_sum)
            j0 = max(0, -dx)
            j1 = min(self.nx, self.nx - dx)
            k0 = max(0, -dy)
            k1 = min(self.ny, self.ny - dy)
            if j1 > j0 and k1 > k0:
                src = (slice(j0 + dx, j1 + dx), slice(k0 + dy, k1 + dy))
                dst = (slice(j0, j1), slice(k0, k1))
                new_counts[dst] = self.counts[src]
                new_color[dst] = self.color_sum[src]
            self.counts = new_counts
            self.color_sum = new_color
        self.origin = np.array([ox, oy, self.z_min])
        self.occupied = self.counts > 0
        self.tree3d = None
        self.tree2d = None
        self.dirty = True
        return True

    def filter_robot(self, points, robot, base, joints):
        keep = np.ones(len(points), dtype=bool)
        matrix = core.base_matrix(base)
        low = np.array([-core.BASE_HALF_X, -core.BASE_HALF_Y, -core.BASE_HEIGHT])
        high = np.array([core.BASE_HALF_X, core.BASE_HALF_Y, core.BASE_TOP])
        pad = self.robot_padding
        local = (points - matrix[:3, 3]) @ matrix[:3, :3]
        inside = np.all((local >= low - pad) & (local <= high + pad), axis=1)
        keep &= ~inside
        distance = np.hypot(points[:, 0] - matrix[0, 3], points[:, 1] - matrix[1, 3])
        near = np.nonzero(keep & (distance < 1.2))[0]
        if len(near) and robot is not None and joints is not None:
            centers, radii, _ = robot.arm_spheres(joints)
            centers = centers @ matrix[:3, :3].T + matrix[:3, 3]
            near_points = points[near]
            for center, radius in zip(centers, radii):
                gap = np.linalg.norm(near_points - center, axis=1)
                remove = gap < radius + pad
                if np.any(remove):
                    keep[near[remove]] = False
                    near = near[~remove]
                    near_points = near_points[~remove]
                    if not len(near):
                        break
        return keep

    def integrate(self, depth, intrinsic, camera_pose, rgb=None,
                  robot=None, base=None, joints=None):
        if base is not None:
            self.recenter(base[0], base[1])
        stride = self.pixel_stride
        if stride > 1:
            depth = depth[::stride, ::stride]
            intrinsic = np.asarray(intrinsic, dtype=float).copy()
            intrinsic[0, 0] /= stride
            intrinsic[1, 1] /= stride
            intrinsic[0, 2] /= stride
            intrinsic[1, 2] /= stride
            if rgb is not None:
                rgb = rgb[::stride, ::stride]
        points, rows, columns = scan_core.unproject(depth, intrinsic)
        if not len(points):
            return 0
        keep = (points[:, 2] >= self.min_range) & (points[:, 2] <= self.max_range)
        points = points[keep]
        rows = rows[keep]
        columns = columns[keep]
        world = scan_core.transform_points(points, camera_pose)
        keep = world[:, 2] >= self.floor_cutoff
        world = world[keep]
        rows = rows[keep]
        columns = columns[keep]
        if robot is not None and base is not None and joints is not None and len(world):
            keep = self.filter_robot(world, robot, base, joints)
            world = world[keep]
            rows = rows[keep]
            columns = columns[keep]
        if not len(world):
            return 0
        indices = np.floor((world - self.origin) / self.resolution).astype(np.int32)
        inside = ((indices[:, 0] >= 0) & (indices[:, 0] < self.nx) &
                  (indices[:, 1] >= 0) & (indices[:, 1] < self.ny) &
                  (indices[:, 2] >= 0) & (indices[:, 2] < self.nz))
        if not np.any(inside):
            return 0
        indices = indices[inside]
        rows = rows[inside]
        columns = columns[inside]
        flat = np.ravel_multi_index(indices.T, self.shape)
        total = self.nx * self.ny * self.nz
        self.counts += np.bincount(flat, minlength=total).reshape(self.shape).astype(np.int32)
        if rgb is not None:
            pixels = rgb[rows, columns]
            for channel in range(3):
                values = np.bincount(
                    flat, weights=pixels[:, channel].astype(np.float64),
                    minlength=total).reshape(self.shape)
                self.color_sum[..., channel] += values.astype(np.float32)
        self.occupied = self.counts > 0
        self.tree3d = None
        self.tree2d = None
        self.dirty = True
        return int(len(flat))

    def rebuild_index(self):
        self.occupied2d = np.any(self.occupied, axis=2)
        if np.any(self.occupied):
            indices = np.argwhere(self.occupied)
            points = self.origin + (indices + 0.5) * self.resolution
            self.tree3d = cKDTree(points)
        else:
            self.tree3d = None
        if np.any(self.occupied2d):
            indices = np.argwhere(self.occupied2d)
            points = self.origin[:2] + (indices + 0.5) * self.resolution
            self.tree2d = cKDTree(points)
        else:
            self.tree2d = None
        self.dirty = False

    def ensure_index(self):
        if self.tree3d is None or self.tree2d is None or self.dirty:
            self.rebuild_index()

    def update_clearance(self):
        if np.any(self.occupied):
            distance = distance_transform_edt(~self.occupied) * self.resolution
            self.clearance = (distance - 0.5 * self.resolution).astype(np.float32)
        else:
            self.clearance.fill(np.inf)
        band = np.any(self.occupied, axis=2)
        self.occupied2d = band
        if np.any(band):
            distance2d = distance_transform_edt(~band) * self.resolution
            self.clearance2d = (distance2d - 0.5 * self.resolution).astype(np.float32)
        else:
            self.clearance2d.fill(np.inf)

    def sphere_clearance(self, centers, radii):
        centers = np.asarray(centers, dtype=float).reshape(-1, 3)
        radii = np.asarray(radii, dtype=float).reshape(-1)
        if not len(centers):
            return math.inf, 'local_map'
        self.ensure_index()
        if self.tree3d is None:
            return math.inf, 'local_map'
        distances, _ = self.tree3d.query(centers)
        values = distances - 0.5 * self.resolution - radii
        indices = np.floor((centers - self.origin) / self.resolution).astype(int)
        inside = ((indices[:, 0] >= 0) & (indices[:, 0] < self.nx) &
                  (indices[:, 1] >= 0) & (indices[:, 1] < self.ny) &
                  (indices[:, 2] >= 0) & (indices[:, 2] < self.nz))
        occupied = np.zeros(len(centers), dtype=bool)
        occupied[inside] = self.occupied[
            indices[inside, 0], indices[inside, 1], indices[inside, 2]]
        values[occupied] = -0.5 * self.resolution - radii[occupied]
        return float(np.min(values)), 'local_map'

    def base_clearance(self, base):
        self.ensure_index()
        if self.tree2d is None:
            return math.inf, 'local_map'
        matrix = core.base_matrix(base)
        outline = core.footprint_outline()
        world = outline @ matrix[:2, :2].T + matrix[:2, 3]
        distances, _ = self.tree2d.query(world)
        values = distances - 0.5 * self.resolution
        center = matrix[:2, 3]
        cell = np.floor((center - self.origin[:2]) / self.resolution).astype(int)
        if (0 <= cell[0] < self.nx and 0 <= cell[1] < self.ny and
                self.occupied2d[cell[0], cell[1]]):
            return -float(core.BASE_HALF_Y), 'local_map'
        indices = np.floor((world - self.origin[:2]) / self.resolution).astype(int)
        inside = ((indices[:, 0] >= 0) & (indices[:, 0] < self.nx) &
                  (indices[:, 1] >= 0) & (indices[:, 1] < self.ny))
        touched = np.zeros(len(world), dtype=bool)
        touched[inside] = self.occupied2d[indices[inside, 0], indices[inside, 1]]
        if np.any(touched):
            return -float(core.BASE_HALF_Y), 'local_map'
        return float(np.min(values)), 'local_map'

    def occupancy_grid2d(self):
        self.ensure_index()
        data = np.where(self.occupied2d.T, 100, 0).astype(np.int8)
        return {
            'resolution': self.resolution,
            'width': self.nx,
            'height': self.ny,
            'origin': [float(self.origin[0]), float(self.origin[1]), 0.0],
            'data': data,
        }

    def colored_points(self, min_count=1):
        mask = self.counts >= int(min_count)
        indices = np.argwhere(mask)
        if not len(indices):
            return np.zeros((0, 3)), np.zeros((0, 3), dtype=np.uint8)
        points = self.origin + (indices + 0.5) * self.resolution
        weights = self.counts[mask].astype(np.float32)
        colors = self.color_sum[mask] / np.maximum(weights[:, None], 1.0)
        return points, np.clip(colors, 0, 255).astype(np.uint8)

    def save(self, path):
        np.savez_compressed(
            str(path),
            counts=self.counts,
            color_sum=self.color_sum,
            origin=self.origin,
            resolution=self.resolution,
            shape=np.array(self.shape),
            size_x=self.size_x,
            size_y=self.size_y,
            z_min=self.z_min,
            z_max=self.z_max,
            min_range=self.min_range,
            max_range=self.max_range,
            robot_padding=self.robot_padding,
            floor_cutoff=self.floor_cutoff,
        )

    @classmethod
    def load(cls, path):
        with np.load(str(path)) as data:
            shape = tuple(int(value) for value in data['shape'])
            resolution = float(data['resolution'])
            size_x = float(data['size_x'])
            size_y = float(data['size_y'])
            z_min = float(data['z_min'])
            z_max = float(data['z_max'])
            grid = cls(resolution, size_x, size_y, z_min, z_max,
                       min_range=float(data['min_range']),
                       max_range=float(data['max_range']),
                       robot_padding=float(data['robot_padding']))
            grid.floor_cutoff = float(data['floor_cutoff'])
            grid.origin = np.asarray(data['origin'], dtype=float)
            grid.counts = np.asarray(data['counts'], dtype=np.int32).reshape(shape)
            grid.color_sum = np.asarray(data['color_sum'], dtype=np.float32).reshape(shape + (3,))
            grid.occupied = grid.counts > 0
            grid.dirty = True
        return grid


class MapSnapshot:
    def __init__(self, resolution=0.07):
        self.resolution = float(resolution)
        self.points = np.zeros((0, 3))
        self.count = 0
        self.tree3d = None
        self.tree2d = None

    def update(self, points):
        data = np.asarray(points, dtype=float).reshape(-1, 3)
        self.points = data.copy()
        self.count = len(data)
        if not self.count:
            self.tree3d = None
            self.tree2d = None
            return
        self.tree3d = cKDTree(data)
        self.tree2d = cKDTree(np.unique(data[:, :2], axis=0))

    def sphere_clearance(self, centers, radii):
        centers = np.asarray(centers, dtype=float).reshape(-1, 3)
        radii = np.asarray(radii, dtype=float).reshape(-1)
        if not len(centers) or self.tree3d is None:
            return math.inf, 'local_map'
        distances, _ = self.tree3d.query(centers)
        values = distances - 0.5 * self.resolution - radii
        return float(np.min(values)), 'local_map'

    def base_clearance(self, base):
        if self.tree2d is None:
            return math.inf, 'local_map'
        matrix = core.base_matrix(base)
        outline = core.footprint_outline()
        world = outline @ matrix[:2, :2].T + matrix[:2, 3]
        distances, _ = self.tree2d.query(world)
        if float(np.min(distances)) < 0.5 * self.resolution:
            return -float(core.BASE_HALF_Y), 'local_map'
        center_distance = float(self.tree2d.query(matrix[:2, 3])[0])
        if center_distance < 0.5 * self.resolution:
            return -float(core.BASE_HALF_Y), 'local_map'
        return float(np.min(distances) - 0.5 * self.resolution), 'local_map'


def points_from_cloud(msg):
    count = int(msg.width) * int(msg.height)
    if count == 0 or msg.point_step < 12:
        return None
    offsets = {field.name: field.offset for field in msg.fields}
    if not all(name in offsets for name in ('x', 'y', 'z')):
        return None
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.height > 1:
        rows = raw[:msg.height * msg.row_step].reshape(msg.height, msg.row_step)
        raw = rows[:, :msg.width * msg.point_step]
    else:
        raw = raw[:msg.width * msg.point_step]
    records = raw.reshape(count, msg.point_step)
    points = np.empty((count, 3), dtype=float)
    for index, name in enumerate(('x', 'y', 'z')):
        start = offsets[name]
        points[:, index] = np.frombuffer(
            np.ascontiguousarray(records[:, start:start + 4]).tobytes(),
            dtype=np.float32)
    return points
