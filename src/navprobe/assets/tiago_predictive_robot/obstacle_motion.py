"""Forecast tracked cylinders using the known wall map and project bounce rule."""

import numpy as np


def predict_motion(position, velocity, times, wall_centers, tile_size, radius=0.35):
    """Return positions and velocities at increasing times measured from now.

    A wall reverses the velocity component normal to its face. The 0.05 m
    buffer and lateral radius account for the simulator's center/edge probes.
    Only observed motion and mapped walls are used, never true obstacle state.
    """
    position = np.asarray(position, dtype=float).copy()
    velocity = np.asarray(velocity, dtype=float).copy()
    times = np.asarray(times, dtype=float)
    walls = np.asarray(wall_centers, dtype=float).reshape(-1, 2)
    if len(walls) == 0:
        positions = position + times[:, None] * velocity
        velocities = np.repeat(velocity[None], len(times), axis=0)
        return positions, velocities

    positions = []
    velocities = []
    elapsed = 0.0
    half_size = tile_size / 2
    for time in times:
        while elapsed < time - 1e-9:
            dt = min(0.02, time - elapsed)
            start = position.copy()
            for axis in (0, 1):
                sign = np.sign(velocity[axis])
                travel = abs(velocity[axis]) * dt
                if travel < 1e-12:
                    continue
                other_axis = 1 - axis
                overlaps = np.abs(walls[:, other_axis] - start[other_axis]) <= half_size + radius
                distances = sign * (walls[:, axis] - sign * half_size - start[axis])
                ahead = distances[(distances > 0) & overlaps]
                distance = float("inf")
                if len(ahead):
                    distance = float(ahead.min())
                to_bounce = max(0.0, distance - radius - 0.05)
                if to_bounce <= travel:
                    # Move to the bounce, then travel back for the remaining time.
                    position[axis] += sign * (2 * to_bounce - travel)
                    velocity[axis] *= -1
                else:
                    position[axis] += velocity[axis] * dt
            elapsed += dt
        positions.append(position.copy())
        velocities.append(velocity.copy())
    return np.asarray(positions).reshape(-1, 2), np.asarray(velocities).reshape(-1, 2)
