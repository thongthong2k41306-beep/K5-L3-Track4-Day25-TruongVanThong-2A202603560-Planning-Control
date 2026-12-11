"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, W_MAX, GridSpec, lidar_scan, path_length, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = q
    heading = q1 + q2
    return np.array([l1 * math.cos(q1) + l2 * math.cos(heading),
                     l1 * math.sin(q1) + l2 * math.sin(heading)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    distance = math.hypot(x, y)
    inner, outer = abs(l1 - l2), l1 + l2
    tolerance = 4 * math.ulp(outer)
    if not inner - tolerance <= distance <= outer + tolerance:
        return None
    if l1 == 0 or l2 == 0:
        return np.array([wrap(math.atan2(y, x)), 0.0])

    # Use the half-angle form of the law of cosines near both reach limits.
    distance = min(max(distance, inner), outer)
    sin_half = math.sqrt((outer - distance) * (outer + distance))
    cos_half = math.sqrt((distance - inner) * (distance + inner))
    q2 = 2 * math.atan2(sin_half, cos_half)
    if elbow_up:
        q2 = -q2
    if distance == 0:
        return np.array([0.0, -math.pi])
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return wrap([q1, q2])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    source = np.asarray(occ, dtype=bool)
    inflated = source.copy()
    if radius <= 0 or not source.any():
        return inflated

    nx, ny = source.shape
    reach = radius / res
    limit = math.ceil(reach)
    radius_sq = math.nextafter(reach * reach, math.inf)
    for di in range(-min(limit, nx - 1), min(limit, nx - 1) + 1):
        for dj in range(-min(limit, ny - 1), min(limit, ny - 1) + 1):
            if di * di + dj * dj > radius_sq:
                continue
            rows = slice(max(0, di), min(nx, nx + di))
            cols = slice(max(0, dj), min(ny, ny + dj))
            src_rows = slice(max(0, -di), min(nx, nx - di))
            src_cols = slice(max(0, -dj), min(ny, ny - dj))
            inflated[rows, cols] |= source[src_rows, src_cols]
    return inflated
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.array(occ, dtype=bool, copy=True)
    distances = np.asarray(ranges, dtype=float)
    headings = np.asarray(angles, dtype=float) + pose[2]
    valid = (distances >= 0) & (distances < max_range) & np.isfinite(headings)
    directions = np.column_stack((np.cos(headings[valid]), np.sin(headings[valid])))
    points = np.asarray(pose[:2]) + distances[valid, None] * directions
    cells = np.floor((points - (spec.x0, spec.y0)) / spec.res).astype(int)
    inside = np.all((cells >= 0) & (cells < spec.shape), axis=1)
    i, j = cells[inside].T
    hits[i, j] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    occ = np.asarray(occ, dtype=bool)
    start, goal = tuple(start), tuple(goal)
    nx, ny = occ.shape
    for i, j in (start, goal):
        if not (0 <= i < nx and 0 <= j < ny) or occ[i, j]:
            return None, 0

    diagonal = math.sqrt(2)
    moves = ((1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
             (1, 1, diagonal), (1, -1, diagonal), (-1, 1, diagonal), (-1, -1, diagonal))

    def heuristic(cell):
        dx, dy = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
        return max(dx, dy) + (diagonal - 1) * min(dx, dy)

    queue = [(heuristic(start), 0.0, start)]
    costs = {start: 0.0}
    parents = {}
    expanded = set()
    while queue:
        _, negative_cost, cell = heapq.heappop(queue)
        if cell in expanded:
            continue
        expanded.add(cell)
        if cell == goal:
            path = [cell]
            while cell != start:
                cell = parents[cell]
                path.append(cell)
            return path[::-1], len(expanded)

        i, j = cell
        for di, dj, step_cost in moves:
            ni, nj = neighbor = (i + di, j + dj)
            if not (0 <= ni < nx and 0 <= nj < ny) or occ[neighbor] or neighbor in expanded:
                continue
            if di and dj and (occ[ni, j] or occ[i, nj]):
                continue
            cost = -negative_cost + step_cost
            if cost < costs.get(neighbor, math.inf):
                costs[neighbor] = cost
                parents[neighbor] = cell
                heapq.heappush(queue, (cost + heuristic(neighbor), -cost, neighbor))
    return None, len(expanded)
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    low, high = np.asarray(bounds, dtype=float).reshape(2, 2)
    points = np.empty((n_iter + 1, 2))
    costs = np.empty(n_iter + 1)
    points[0], costs[0] = start, 0.0
    parents = [-1]
    children = [set()]
    goal_edges = {}
    distance_to_goal = float(np.linalg.norm(start - goal))
    first_iter = None
    if distance_to_goal <= goal_tol and is_free(start, goal):
        goal_edges[0] = distance_to_goal
        first_iter = 0

    for iteration in range(n_iter):
        node = len(parents)
        sample = goal if rng.random() < goal_bias else rng.uniform(low, high)
        distances = np.linalg.norm(points[:node] - sample, axis=1)
        nearest = int(distances.argmin())
        distance = distances[nearest]
        if distance <= 1e-12:
            continue
        origin = points[nearest]
        new = sample if distance <= step else origin + (sample - origin) * (step / distance)
        edge_lengths = np.linalg.norm(points[:node] - new, axis=1)
        if edge_lengths.min() <= 1e-12 or not is_free(origin, new):
            continue

        neighbors = np.flatnonzero(edge_lengths <= radius)
        nearby_costs = costs[neighbors] + edge_lengths[neighbors]
        parent, cost = nearest, costs[nearest] + edge_lengths[nearest]
        for order in np.argsort(nearby_costs, kind="stable"):
            if nearby_costs[order] >= cost:
                break
            candidate = int(neighbors[order])
            if is_free(points[candidate], new):
                parent, cost = candidate, nearby_costs[order]
                break

        points[node], costs[node] = new, cost
        parents.append(parent)
        children.append(set())
        children[parent].add(node)
        for neighbor in neighbors:
            rewired_cost = cost + edge_lengths[neighbor]
            if rewired_cost >= costs[neighbor] - 1e-12 or not is_free(new, points[neighbor]):
                continue
            children[parents[neighbor]].remove(neighbor)
            parents[neighbor] = node
            children[node].add(neighbor)
            # Rewiring reduces every descendant's cost by the same amount.
            saving = costs[neighbor] - rewired_cost
            costs[neighbor] = rewired_cost
            pending = list(children[neighbor])
            while pending:
                descendant = pending.pop()
                costs[descendant] -= saving
                pending.extend(children[descendant])

        distance_to_goal = float(np.linalg.norm(new - goal))
        if distance_to_goal <= goal_tol and is_free(new, goal):
            goal_edges[node] = distance_to_goal
            if first_iter is None:
                first_iter = iteration

    info = {"n_nodes": len(parents), "cost": math.inf, "first_iter": first_iter}
    if not goal_edges:
        return None, info

    node = min(goal_edges, key=lambda candidate: costs[candidate] + goal_edges[candidate])
    reverse_path = [goal] if goal_edges[node] > 0 else []
    while node != -1:
        reverse_path.append(points[node])
        node = parents[node]
    path = np.asarray(reverse_path[::-1])
    info["cost"] = path_length(path)
    return path, info
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    points = np.array(path, dtype=float, copy=True).reshape(-1, 2)
    for _ in range(n_iter):
        if len(points) < 3:
            break
        first, last = sorted(rng.choice(len(points), size=2, replace=False))
        if last > first + 1 and is_free(points[first], points[last]):
            points = np.concatenate((points[:first + 1], points[last:]))
    return points
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    points = resample(np.asarray(path, dtype=float).reshape(-1, 2), spacing)
    ab = points[1:-1] - points[:-2]
    bc = points[2:] - points[1:-1]
    twice_area = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    denominator = (np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1)
                   * np.linalg.norm(ab + bc, axis=1))
    return np.divide(2 * twice_area, denominator, out=np.zeros_like(denominator), where=denominator > 0)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    points = np.asarray(path, dtype=float)
    x, y, yaw = pose
    window_end = idx + 1
    length = 0.0
    while window_end < len(points):
        dx, dy = points[window_end] - points[window_end - 1]
        length += math.hypot(dx, dy)
        if length > 2 * lookahead + 1e-12:
            break
        window_end += 1

    offsets = points[idx:] - (x, y)
    distances = np.hypot(offsets[:, 0], offsets[:, 1])
    nearest = int(distances[:window_end - idx].argmin())
    ahead = np.flatnonzero(distances[nearest:] >= lookahead)
    target_offset = nearest + ahead[0] if ahead.size else len(offsets) - 1
    target = points[idx + target_offset]
    distance = distances[target_offset]
    if distance <= 1e-12:
        return 0.0, 0.0, idx + nearest, target

    dx, dy = offsets[target_offset]
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2:
        return 0.0, math.copysign(w_max, alpha), idx + nearest, target
    turn_rate = 2 * v_ref * math.sin(alpha) / distance
    if abs(turn_rate) > w_max:
        v_ref *= w_max / abs(turn_rate)
        turn_rate = math.copysign(w_max, turn_rate)
    return v_ref, turn_rate, idx + nearest, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def _follow_step(state, path, idx, lookahead, v_ref, distance_to_goal):
    if distance_to_goal < lookahead:
        v_ref = max(min(0.1, v_ref), v_ref * distance_to_goal / lookahead)
    v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_ref)
    return unicycle_step(state, v, w), idx


def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    path = resample(path)
    pose = world.start if start_pose is None else start_pose
    state = np.array([*pose, 0.0, 0.0], dtype=float)
    trajectory = [state]
    idx = 0
    max_steps = max(0, math.ceil(round(max_time / DT, 12)))
    for step in range(max_steps + 1):
        distance = math.dist(state[:2], path[-1])
        if world.collides(state[:2]):
            status = "collision"
            break
        if distance <= goal_tol:
            status = "goal"
            break
        if step == max_steps:
            status = "timeout"
            break
        state, idx = _follow_step(state, path, idx, lookahead, v_ref, distance)
        trajectory.append(state)
    return {"status": status, "time": step * DT, "traj": np.asarray(trajectory)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    x0, y0, x1, y1 = world.bounds
    spec = GridSpec(x0, y0, res, math.ceil((x1 - x0) / res), math.ceil((y1 - y0) / res))
    hits = np.zeros(spec.shape, dtype=bool)
    goal_cell = spec.to_cell(world.goal)
    rng = np.random.default_rng(seed)
    state = np.array([*world.start, 0.0, 0.0], dtype=float)
    trajectory = [state]
    n_replans = 0
    period = max(1, math.ceil(round(replan_every / DT, 12)))
    max_steps = max(0, math.ceil(round(max_time / DT, 12)))

    for step in range(max_steps + 1):
        distance = math.dist(state[:2], world.goal)
        if world.collides(state[:2]):
            status = "collision"
            break
        if distance <= goal_tol:
            status = "goal"
            break
        if step == max_steps:
            status = "timeout"
            break
        if step % period == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, blocked = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            start_cell = spec.to_cell(state[:2])
            for cell in (start_cell, goal_cell):
                if spec.inside(cell) and blocked[cell]:
                    marker = np.zeros_like(blocked)
                    marker[cell] = True
                    blocked &= ~inflate_grid(marker, res, inflate)

            cells, _ = astar(blocked, start_cell, goal_cell)
            n_replans += 1
            if cells is None:
                status = "no_path"
                break
            path = spec.to_xy(cells)
            if len(path) == 1:
                path = np.array([state[:2], world.goal])
            else:
                path[0], path[-1] = state[:2], world.goal
            path = resample(path)
            idx = 0

        state, idx = _follow_step(state, path, idx, lookahead, v_ref, distance)
        trajectory.append(state)
    return {"status": status, "time": step * DT, "traj": np.asarray(trajectory),
            "n_replans": n_replans, "map_hits": int(hits.sum())}
    # END BONUS
