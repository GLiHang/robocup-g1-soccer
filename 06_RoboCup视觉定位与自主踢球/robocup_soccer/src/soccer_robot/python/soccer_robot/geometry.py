import math
import numpy as np
from scipy.spatial import cKDTree


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def field_map():
    segments = [(-4.5, -3., 4.5, -3.), (-4.5, 3., 4.5, 3.),
                (-4.5, -3., -4.5, 3.), (4.5, -3., 4.5, 3.), (0., -3., 0., 3.)]
    for side in [-1, 1]:
        segments += [(side*3.1, -1.8, side*3.1, 1.8),
                     (side*3.1, -1.8, side*4.5, -1.8), (side*3.1, 1.8, side*4.5, 1.8)]
    points, normals = [], []
    for x1, y1, x2, y2 in segments:
        a, b = np.array([x1, y1]), np.array([x2, y2])
        tangent = (b-a)/np.linalg.norm(b-a)
        normal = np.array([-tangent[1], tangent[0]])
        for t in np.linspace(0., 1., max(2, int(np.linalg.norm(b-a)/.035))):
            points.append(a+t*(b-a)); normals.append(normal)
    for angle in np.linspace(0, 2*math.pi, 150, endpoint=False):
        normal = np.array([math.cos(angle), math.sin(angle)])
        points.append(.75*normal); normals.append(normal)
    return np.array(points), np.array(normals)


MAP_POINTS, MAP_NORMALS = field_map()
MAP_TREE = cKDTree(MAP_POINTS)


def pair_pose(local, world):
    local, world = np.asarray(local), np.asarray(world)
    a, b = local[1]-local[0], world[1]-world[0]
    yaw = wrap(math.atan2(b[1], b[0])-math.atan2(a[1], a[0]))
    xy = world.mean(axis=0)-rotation(yaw)@local.mean(axis=0)
    return np.array([xy[0], xy[1], yaw])


def match_field(points, seed, goal_posts=None):
    """Robust point-to-line ICP with optional observed goal-post anchors.

    Goal assignment uses an initial pose / odometry prediction to resolve the
    180-degree symmetry of the untextured field. It never reads simulator poses.
    """
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    seed = np.asarray(seed, dtype=float)
    candidates = [(seed.copy(), None)]
    if goal_posts is not None:
        posts = np.asarray(goal_posts).reshape(2, 2)
        for side in [-1, 1]:
            for order in [-1, 1]:
                world = np.array([[4.5*side, 1.3*order], [4.5*side, -1.3*order]])
                pose = pair_pose(posts, world)
                if np.linalg.norm(pose[:2]-seed[:2]) < 2.0 and abs(wrap(pose[2]-seed[2])) < 1.1:
                    candidates.append((pose, world))
    best = None
    for initial, anchors in candidates:
        pose = initial.copy()
        H, residuals, used = None, None, 0
        for iteration in range(12):
            R = rotation(pose[2])
            transformed = points@R.T+pose[:2]
            distances, indices = MAP_TREE.query(transformed)
            mask = distances < .30
            selected, transformed = points[mask], transformed[mask]
            normals, target = MAP_NORMALS[indices[mask]], MAP_POINTS[indices[mask]]
            residual = np.sum(normals*(transformed-target), axis=1)
            derivative = selected@np.array([[-math.sin(pose[2]), math.cos(pose[2])],
                                          [-math.cos(pose[2]), -math.sin(pose[2])]])
            J = np.column_stack([normals, np.sum(normals*derivative, axis=1)])
            weights = np.minimum(1., .045/np.maximum(abs(residual), 1e-6))
            if anchors is not None:
                predicted = np.asarray(goal_posts)@R.T+pose[:2]
                diff = (predicted-anchors).reshape(-1)
                for i, p in enumerate(np.asarray(goal_posts)):
                    d = np.array([-math.sin(pose[2])*p[0]-math.cos(pose[2])*p[1],
                                   math.cos(pose[2])*p[0]-math.sin(pose[2])*p[1]])
                    J = np.vstack([J, [1., 0., d[0]], [0., 1., d[1]]])
                residual = np.r_[residual, diff]
                weights = np.r_[weights, [40., 40., 40., 40.]]
            if len(residual) < (4 if anchors is not None else 30):
                break
            H = J.T@(weights[:, None]*J)
            if np.linalg.eigvalsh(H).min() < .25:
                break
            delta = -np.linalg.solve(H+np.eye(3)*1e-6, J.T@(weights*residual))
            delta[:2] = np.clip(delta[:2], -.15, .15)
            delta[2] = np.clip(delta[2], -.08, .08)
            pose += delta; pose[2] = wrap(pose[2])
            residuals, used = residual, int(mask.sum())
            if np.linalg.norm(delta) < .0005:
                break
        if H is None or residuals is None or (used < 30 and anchors is None):
            continue
        eigen = np.linalg.eigvalsh(H)
        rms = float(np.sqrt(np.mean(np.minimum(residuals**2, .3**2))))
        if rms > .14 or eigen.min() < 1. or eigen.max()/eigen.min() > 10000:
            continue
        if abs(pose[0]) > 5.5 or abs(pose[1]) > 4.:
            continue
        score = rms+.012*np.linalg.norm(pose[:2]-seed[:2])+.02*abs(wrap(pose[2]-seed[2]))
        covariance = np.maximum(np.diag(np.linalg.inv(H))*max(rms**2, .0025), [.0025, .0025, .0009])
        if anchors is None:
            covariance = np.maximum(covariance, [.012, .012, .0025])
        if best is None or score < best['score']:
            best = dict(pose=pose, covariance=covariance, rms=rms, score=score,
                        points=used, goal_anchors=anchors is not None)
    return best


def behind_ball(robot, ball, goal, stand_off=.48):
    robot, ball, goal = map(lambda v: np.asarray(v, dtype=float), [robot, ball, goal])
    direction = goal-ball
    direction /= max(np.linalg.norm(direction), 1e-6)
    stand = ball-stand_off*direction
    # Go around the ball when starting on its goal-facing side.
    relative = robot-ball
    if np.dot(relative, direction) > -.22 and np.linalg.norm(relative) < 1.0:
        side = np.array([-direction[1], direction[0]])
        sign = 1. if np.dot(relative, side) >= 0 else -1.
        return ball-.55*direction+sign*.62*side, direction, True
    return stand, direction, False


def body_velocity(error, heading_error, max_forward=.27):
    error = np.asarray(error)
    yaw = np.clip(2.1*heading_error, -.9, .9)
    if abs(heading_error) > .65:
        return 0., 0., float(yaw)
    x = np.clip(.85*error[0], -.17, max_forward)
    y = np.clip(.8*error[1], -.14, .14)
    x *= max(.0, math.cos(heading_error))
    return float(x), float(y), float(yaw)
