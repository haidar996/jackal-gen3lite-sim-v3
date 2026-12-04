import math

import numpy as np
from scipy.spatial.transform import Rotation
from urdf_parser_py.urdf import URDF

from jackal_gen3lite_teleop.substation_spec import build_items

ARM_JOINTS = ['arm_0_joint_%d' % i for i in range(1, 7)]
CAMERA_LINK = 'camera_0_link'

BASE_HEIGHT = 0.064
ARM_OFFSET_X = 0.08
BASE_HALF_X = 0.26
BASE_HALF_Y = 0.23
BASE_TOP = 0.27
DECK_HALF_X = 0.23
DECK_HALF_Y = 0.215
DECK_TOP = 0.19
COLUMN_TOP = 0.34
COLUMN_RADIUS = 0.055
LIDAR_LOW = np.array([-0.20, -0.035, 0.18])
LIDAR_HIGH = np.array([-0.14, 0.035, 0.265])

OBSTACLE_MARGIN = 0.05
FLOOR_MARGIN = 0.03
BODY_MARGIN = 0.02
LIMIT_MARGIN = 0.12
MAX_HEIGHT = 1.25

MAX_LINEAR = 0.25
MAX_ANGULAR = 0.6
MAX_JOINT = 0.5
LINEAR_ACCEL = 0.5
ANGULAR_ACCEL = 1.5
JOINT_ACCEL = 1.0
POSITION_TOLERANCE = 0.025
YAW_TOLERANCE = 0.03
JOINT_TOLERANCE = 0.01

TUCK_POSE = np.array([0.0, 0.3, 1.9, 0.0, 0.9, 0.0])


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def make_pose(position, quaternion):
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    pose[:3, 3] = position
    return pose


def base_matrix(base):
    x, y, yaw = base
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, BASE_HEIGHT], [0, 0, 0, 1]], dtype=float)


def pose_error(current, target):
    position = target[:3, 3] - current[:3, 3]
    rotation = Rotation.from_matrix(target[:3, :3] @ current[:3, :3].T).as_rotvec()
    return position, rotation


class Robot:
    def __init__(self, urdf_xml):
        model = URDF.from_xml_string(urdf_xml)
        names = []
        link = CAMERA_LINK
        while link != 'base_link':
            joint_name, link = model.parent_map[link]
            names.append(joint_name)
        self.chain = []
        lower, upper = [], []
        for name in reversed(names):
            joint = model.joint_map[name]
            origin = np.eye(4)
            if joint.origin:
                origin[:3, :3] = Rotation.from_euler('xyz', joint.origin.rpy or [0, 0, 0]).as_matrix()
                origin[:3, 3] = joint.origin.xyz or [0, 0, 0]
            index = ARM_JOINTS.index(name) if name in ARM_JOINTS else None
            axis = np.array(joint.axis, dtype=float) if index is not None else None
            self.chain.append((joint.child, origin, index, axis))
            if index is not None:
                lower.append(joint.limit.lower)
                upper.append(joint.limit.upper)
        self.lower = np.array(lower) + LIMIT_MARGIN
        self.upper = np.array(upper) - LIMIT_MARGIN

    def frames(self, q):
        pose = np.eye(4)
        frames = {}
        axes = [None] * 6
        for child, origin, index, axis in self.chain:
            pose = pose @ origin
            if index is not None:
                axes[index] = (pose[:3, :3] @ axis, pose[:3, 3].copy())
                turn = np.eye(4)
                turn[:3, :3] = axis_rotation(axis, q[index])
                pose = pose @ turn
            frames[child] = pose
        return frames, axes

    def camera(self, q):
        return self.frames(q)[0][CAMERA_LINK]

    def ik(self, target, seed, iterations=80):
        q = np.clip(np.array(seed, dtype=float), self.lower, self.upper)
        for _ in range(iterations):
            frames, axes = self.frames(q)
            camera = frames[CAMERA_LINK]
            position, rotation = pose_error(camera, target)
            if np.linalg.norm(position) < 0.002 and np.linalg.norm(rotation) < 0.01:
                return q
            jacobian = np.zeros((6, 6))
            for i, (axis, origin) in enumerate(axes):
                jacobian[:3, i] = cross(axis, camera[:3, 3] - origin)
                jacobian[3:, i] = 0.3 * axis
            error = np.concatenate([position, 0.3 * rotation])
            damping = 1e-4 + 0.02 * float(error @ error)
            step = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping * np.eye(6), error)
            largest = np.max(np.abs(step))
            if largest > 0.3:
                step *= 0.3 / largest
            q = np.clip(q + step, self.lower, self.upper)
        position, rotation = pose_error(self.camera(q), target)
        if np.linalg.norm(position) < 0.01 and np.linalg.norm(rotation) < 0.05:
            return q
        return None

    def arm_spheres(self, q):
        frames = self.frames(q)[0]
        end = frames['arm_0_end_effector_link']
        points = [frames[name][:3, 3] for name in (
            'arm_0_arm_link', 'arm_0_forearm_link', 'arm_0_lower_wrist_link', 'arm_0_upper_wrist_link')]
        points.append(end[:3, 3])
        points.append(end[:3, 3] + 0.13 * end[:3, 2])
        radii = [0.055, 0.05, 0.045, 0.045, 0.05]
        centers, sizes, links = [], [], []
        for i, radius in enumerate(radii):
            count = int(np.linalg.norm(points[i + 1] - points[i]) / 0.04) + 1
            for k in range(count + 1):
                centers.append(points[i] + (points[i + 1] - points[i]) * k / count)
                sizes.append(radius)
                links.append(i)
        camera = frames[CAMERA_LINK]
        for offset in (0.0, -0.047, -0.095):
            centers.append(camera[:3, 3] + camera[:3, :3] @ np.array([-0.008, offset, 0.0]))
            sizes.append(0.03)
            links.append(len(radii))
        return np.array(centers), np.array(sizes), np.array(links)


def axis_rotation(axis, angle):
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    d = 1.0 - c
    return np.array([
        [c + x * x * d, x * y * d - z * s, x * z * d + y * s],
        [y * x * d + z * s, c + y * y * d, y * z * d - x * s],
        [z * x * d - y * s, z * y * d + x * s, c + z * z * d]])


def cross(a, b):
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def footprint_outline():
    xs = np.linspace(-BASE_HALF_X, BASE_HALF_X, 19)
    ys = np.linspace(-BASE_HALF_Y, BASE_HALF_Y, 17)
    points = [(x, y) for x in xs for y in (-BASE_HALF_Y, BASE_HALF_Y)]
    points += [(x, y) for y in ys for x in (-BASE_HALF_X, BASE_HALF_X)]
    return np.array(points)


class World:
    def __init__(self, items=None):
        items = build_items() if items is None else items
        solid = [i for i in items if i['name'] != 'floor' and i['pos'][2] + i['size'][2] / 2 > 0.03]
        self.names = [i['name'] for i in solid]
        centers = np.array([i['pos'] for i in solid], dtype=float).reshape(-1, 3)
        halves = np.array([i['size'] for i in solid], dtype=float).reshape(-1, 3) / 2
        self.low = centers - halves
        self.high = centers + halves
        self.low_boxes = [k for k in range(len(solid)) if self.low[k, 2] < BASE_TOP]
        self.outline = footprint_outline()

    def sphere_clearance(self, centers, radii):
        if not self.names:
            return math.inf, ''
        points = centers[:, None, :]
        outside = np.maximum(np.maximum(self.low - points, points - self.high), 0.0)
        distance = np.linalg.norm(outside, axis=2)
        inside = np.minimum(points - self.low, self.high - points).min(axis=2)
        distance = np.where(inside > 0, -inside, distance) - radii[:, None]
        row, column = np.unravel_index(np.argmin(distance), distance.shape)
        return float(distance[row, column]), self.names[column]

    def base_clearance(self, base):
        if not self.low_boxes:
            return math.inf, ''
        matrix = base_matrix(base)
        centers = (self.low[self.low_boxes, :2] + self.high[self.low_boxes, :2]) / 2
        local = np.abs((centers - matrix[:2, 3]) @ matrix[:2, :2])
        swallowed = np.nonzero((local[:, 0] < BASE_HALF_X) & (local[:, 1] < BASE_HALF_Y))[0]
        if swallowed.size:
            return -BASE_HALF_Y, self.names[self.low_boxes[swallowed[0]]]
        points = self.outline @ matrix[:2, :2].T + matrix[:2, 3]
        low = self.low[self.low_boxes, :2]
        high = self.high[self.low_boxes, :2]
        wide = points[:, None, :]
        outside = np.maximum(np.maximum(low - wide, wide - high), 0.0)
        distance = np.linalg.norm(outside, axis=2)
        inside = np.minimum(wide - low, high - wide).min(axis=2)
        distance = np.where(inside > 0, -inside, distance)
        row, column = np.unravel_index(np.argmin(distance), distance.shape)
        return float(distance[row, column]), self.names[self.low_boxes[column]]


def body_clearance(centers, radii, links):
    low = np.array([-DECK_HALF_X, -DECK_HALF_Y, -BASE_HEIGHT])
    high = np.array([DECK_HALF_X, DECK_HALF_Y, DECK_TOP])
    outside = np.maximum(np.maximum(low - centers, centers - high), 0.0)
    distance = np.linalg.norm(outside, axis=1)
    inside = np.minimum(centers - low, high - centers).min(axis=1)
    deck = np.where(inside > 0, -inside, distance) - radii
    wrist = links >= 2
    radial = np.hypot(centers[wrist, 0] - ARM_OFFSET_X, centers[wrist, 1]) - COLUMN_RADIUS
    above = centers[wrist, 2] - COLUMN_TOP
    column = np.hypot(np.maximum(radial, 0.0), np.maximum(above, 0.0)) - radii[wrist]
    outside = np.maximum(np.maximum(LIDAR_LOW - centers, centers - LIDAR_HIGH), 0.0)
    lidar = np.linalg.norm(outside, axis=1) - radii
    return float(min(deck.min(), column.min(), lidar.min(), self_clearance(centers, radii, links)))


def self_clearance(centers, radii, links):
    smallest = math.inf
    for outer, inner in ((links >= 3, links == 0), (links == 5, links == 1)):
        gap = np.linalg.norm(centers[outer][:, None, :] - centers[inner][None, :, :], axis=2)
        gap -= radii[outer][:, None] + radii[inner][None, :]
        smallest = min(smallest, float(gap.min()))
    return smallest


def clearances(robot, world, base, q):
    centers, radii, links = robot.arm_spheres(q)
    matrix = base_matrix(base)
    placed = centers @ matrix[:3, :3].T + matrix[:3, 3]
    arm, arm_name = world.sphere_clearance(placed, radii)
    chassis, chassis_name = world.base_clearance(base)
    floor = float((placed[:, 2] - radii).min())
    if arm < chassis:
        obstacle, name = arm, arm_name
    else:
        obstacle, name = chassis, chassis_name
    return {'obstacle': obstacle, 'name': name, 'floor': floor,
            'body': body_clearance(centers, radii, links)}


def violation(check):
    if check['obstacle'] < OBSTACLE_MARGIN:
        return 'too close to %s (%.3f m)' % (check['name'], check['obstacle'])
    if check['floor'] < FLOOR_MARGIN:
        return 'too close to the floor (%.3f m)' % check['floor']
    if check['body'] < BODY_MARGIN:
        return 'arm too close to the robot body (%.3f m)' % check['body']
    return None


def worse(check, start):
    limits = (('obstacle', OBSTACLE_MARGIN), ('floor', FLOOR_MARGIN), ('body', BODY_MARGIN))
    for key, margin in limits:
        if check[key] < min(margin, start[key] - 0.003):
            return True
    return False


def comfort_range(height):
    blend = min(max((0.5 - height) / 0.25, 0.0), 1.0)
    return 0.25 + 0.15 * blend, 0.55


def arm_base_distance(base, target):
    x = base[0] + ARM_OFFSET_X * math.cos(base[2])
    y = base[1] + ARM_OFFSET_X * math.sin(base[2])
    return math.hypot(target[0, 3] - x, target[1, 3] - y)


def relative_target(base, target):
    return np.linalg.inv(base_matrix(base)) @ target


class Plan:
    def __init__(self, start, base_goal, arm_goal, tuck):
        self.goal = base_goal
        self.arm_goal = arm_goal
        self.tuck = tuck
        dx = base_goal[0] - start[0]
        dy = base_goal[1] - start[1]
        self.direction = 1.0 if dx * math.cos(start[2]) + dy * math.sin(start[2]) >= 0 else -1.0
        self.phase = 'drive' if math.hypot(dx, dy) > POSITION_TOLERANCE else 'turn'
        self.start_distance = math.hypot(dx, dy)

    def net_motion(self):
        if self.start_distance <= POSITION_TOLERANCE:
            return 'still'
        return 'forward' if self.direction > 0 else 'backward'


def base_command(plan, base):
    dx = plan.goal[0] - base[0]
    dy = plan.goal[1] - base[1]
    distance = math.hypot(dx, dy)
    if plan.phase == 'drive':
        along = plan.direction * (dx * math.cos(base[2]) + dy * math.sin(base[2]))
        if distance < POSITION_TOLERANCE or (distance < 0.1 and along < 0.005):
            plan.phase = 'turn'
        else:
            bearing = math.atan2(dy, dx) + (0.0 if plan.direction > 0 else math.pi)
            error = wrap(bearing - base[2])
            angular = float(np.clip(2.0 * error, -MAX_ANGULAR, MAX_ANGULAR))
            speed = min(MAX_LINEAR, 0.8 * distance + 0.02)
            if abs(error) > 0.35:
                speed = 0.0
            return plan.direction * speed * max(math.cos(error), 0.0) ** 3, angular
    if plan.phase == 'turn':
        error = wrap(plan.goal[2] - base[2])
        if abs(error) < YAW_TOLERANCE:
            plan.phase = 'done'
        else:
            return 0.0, float(np.clip(1.5 * error, -MAX_ANGULAR, MAX_ANGULAR))
    return 0.0, 0.0


def arm_command(plan, base, q):
    goal = plan.arm_goal
    if plan.tuck and plan.phase == 'drive':
        if math.hypot(plan.goal[0] - base[0], plan.goal[1] - base[1]) > 0.3:
            goal = TUCK_POSE
    velocity = 1.5 * (goal - q)
    largest = np.max(np.abs(velocity))
    if largest > MAX_JOINT:
        velocity *= MAX_JOINT / largest
    return velocity


def limit_change(wanted, previous, step):
    return previous + np.clip(wanted - previous, -step, step)


def compute_command(plan, base, q, previous, dt):
    linear, angular = base_command(plan, base)
    wanted = np.concatenate([[linear, angular], arm_command(plan, base, q)])
    steps = np.array([LINEAR_ACCEL, ANGULAR_ACCEL] + [JOINT_ACCEL] * 6) * dt
    return limit_change(wanted, previous, steps)


def integrate(base, q, command, dt):
    linear, angular = command[0], command[1]
    heading = base[2] + 0.5 * angular * dt
    new_base = (base[0] + linear * math.cos(heading) * dt,
                base[1] + linear * math.sin(heading) * dt,
                wrap(base[2] + angular * dt))
    return new_base, q + command[2:] * dt


def finished(plan, q, command):
    if plan.phase != 'done':
        return False
    return np.max(np.abs(plan.arm_goal - q)) < JOINT_TOLERANCE and np.max(np.abs(command)) < 0.05


def rollout(robot, world, plan, base, q, dt=0.1, duration=60.0, command=None):
    start = clearances(robot, world, base, q)
    command = np.zeros(8) if command is None else np.array(command, dtype=float)
    smallest = start['obstacle']
    for _ in range(int(duration / dt)):
        command = compute_command(plan, base, q, command, dt)
        base, q = integrate(base, q, command, dt)
        check = clearances(robot, world, base, q)
        if worse(check, start):
            return False, violation(check)
        smallest = min(smallest, check['obstacle'])
        if finished(plan, q, command):
            return True, smallest
    return False, 'motion does not finish'


def target_problem(world, target):
    point = target[:3, 3]
    if point[2] - 0.03 < FLOOR_MARGIN:
        return 'target is in or too close to the floor (height %.2f m)' % point[2]
    if point[2] > MAX_HEIGHT:
        return 'target is unreachable: height %.2f m is above the arm' % point[2]
    distance, name = world.sphere_clearance(point[None, :], np.array([0.0]))
    if distance < 0:
        return 'target is inside %s' % name
    if distance < OBSTACLE_MARGIN + 0.03:
        return 'target is only %.3f m from %s' % (distance, name)
    return None


def base_candidates(base, target):
    low, high = comfort_range(target[2, 3])
    arm_x = base[0] + ARM_OFFSET_X * math.cos(base[2])
    arm_y = base[1] + ARM_OFFSET_X * math.sin(base[2])
    bearing = math.atan2(target[1, 3] - arm_y, target[0, 3] - arm_x)
    view = math.atan2(target[1, 0], target[0, 0])
    current = arm_base_distance(base, target)
    found = []
    if low <= current <= high:
        found.append((0.0, base))
    approaches = [bearing, base[2], view]
    for offset in (0.6, -0.6, 1.2, -1.2, 1.8, -1.8, math.pi):
        approaches.append(view + offset)
    for approach in approaches:
        for distance in np.linspace(low + 0.02, high - 0.02, 4):
            px = target[0, 3] - distance * math.cos(approach)
            py = target[1, 3] - distance * math.sin(approach)
            for yaw in (base[2], approach, approach + 0.7, approach - 0.7):
                x = px - ARM_OFFSET_X * math.cos(yaw)
                y = py - ARM_OFFSET_X * math.sin(yaw)
                travel = math.hypot(x - base[0], y - base[1])
                turn = 0.0
                if travel > POSITION_TOLERANCE:
                    heading = math.atan2(y - base[1], x - base[0])
                    ahead = abs(wrap(heading - base[2]))
                    if ahead > math.pi / 2:
                        heading += math.pi
                    turn = abs(wrap(heading - base[2])) + abs(wrap(yaw - heading))
                    if current < low and ahead <= math.pi / 2:
                        travel += 1.0
                else:
                    turn = abs(wrap(yaw - base[2]))
                cost = travel + 0.3 * turn + 0.2 * abs(distance - (low + high) / 2)
                found.append((cost, (x, y, wrap(yaw))))
    found.sort(key=lambda item: item[0])
    return [item[1] for item in found]


def make_plan(robot, world, base, q, target, max_solves=400, max_rollouts=25, command=None):
    problem = target_problem(world, target)
    if problem:
        return None, problem
    seeds = [q, np.array([0.0, 0.6, 1.8, 0.0, 0.9, 0.0]), np.array([0.0, -0.4, 1.2, 1.5, -1.0, -1.5]),
             np.array([0.0, 0.3, 2.0, -1.5, -1.2, 1.5])]
    generator = np.random.default_rng(1)
    seeds += list(generator.uniform(robot.lower, robot.upper, (4, 6)))
    candidates = base_candidates(base, target)
    solves = rollouts = 0
    reached = False
    blocked = None
    failed = set()
    for seed in seeds:
        for number, goal in enumerate(candidates):
            if number in failed:
                continue
            if solves >= max_solves or rollouts >= max_rollouts:
                break
            if world.base_clearance(goal)[0] < OBSTACLE_MARGIN:
                blocked = blocked or 'base would be too close to %s' % world.base_clearance(goal)[1]
                failed.add(number)
                continue
            solves += 1
            solution = robot.ik(relative_target(goal, target), seed, 60)
            if solution is None:
                continue
            reached = True
            problem = violation(clearances(robot, world, goal, solution))
            if problem:
                blocked = problem
                continue
            failed.add(number)
            for tuck in (False, True):
                plan = Plan(base, goal, solution, tuck)
                rollouts += 1
                ok, detail = rollout(robot, world, Plan(base, goal, solution, tuck), base, q, command=command)
                if ok:
                    return plan, 'predicted minimum obstacle clearance %.3f m' % detail
                blocked = detail
    if blocked:
        return None, 'no collision-free motion found: %s' % blocked
    if not reached:
        return None, 'target pose is unreachable: the arm has no solution from any base position'
    return None, 'no usable plan found'


def refine_arm_goal(robot, world, plan, base, target):
    solution = robot.ik(relative_target(base, target), plan.arm_goal, 30)
    if solution is None or np.max(np.abs(solution - plan.arm_goal)) > 0.5:
        return False
    if violation(clearances(robot, world, base, solution)):
        return False
    plan.arm_goal = solution
    return True
