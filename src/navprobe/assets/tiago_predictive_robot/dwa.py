"""Local trajectory selection with separately adjustable DWA score terms.

Candidate trajectories are checked against walls and predicted range detections.
"""

import math

import numpy as np

from .obstacle_motion import predict_motion


class DynamicWindowPlanner:
    def __init__(self):
        self.max_speed = 0.8  # m/s
        self.max_reverse_speed = 0.6  # m/s; used only for approaching threats
        self.reverse_warning_time = 3.0  # s before predicted contact
        self.early_retreat_warning_time = 4.0  # s when both side escapes are blocked
        self.side_escape_distance = 0.6  # m forward and sideways to probe an opening
        self.front_threat_angle = math.radians(45.0)  # half-angle for enabling retreat
        self.max_turn_rate = 0.9  # rad/s
        self.max_acceleration = 1.5  # m/s^2, forward/reverse acceleration and braking
        self.max_turn_acceleration = 1.5  # rad/s^2
        self.control_period = 0.1  # s; select a command at 10 Hz
        self.prediction_time = 1.5  # s
        self.prediction_step = 0.1  # s
        self.speed_samples = 5
        self.turn_samples = 15
        self.robot_radius = 0.30  # m; circular footprint approximation
        self.safety_margin = 0.15  # m
        self.front_clearance_weight = 4.0  # front versus side/rear weight of 1
        self.clearance_sectors = 12
        self.clearance_cap = 1.0  # m; larger gaps receive the same score
        self.last_scores = None
        self.obstacle_forecasts = {}

    def obstacle_positions(self, obstacle, times, wall_centers, tile_size):
        """Reuse one wall-aware forecast across all candidates in this tick."""
        center, velocity, radius = obstacle
        times = np.asarray(times)
        if len(wall_centers) == 0:
            return center + times[:, None] * velocity
        key = (id(obstacle), id(wall_centers), tile_size)
        cached = self.obstacle_forecasts.get(key)
        if cached is None or cached[2][-1] < times.max():
            horizon = max(times.max(), self.early_retreat_warning_time, self.prediction_time)
            grid = np.arange(0.0, horizon + 0.1, 0.05)
            positions, _ = predict_motion(center, velocity, grid, wall_centers, tile_size)
            # Keep references so object IDs cannot be reused within this cache.
            cached = (obstacle, wall_centers, grid, positions)
            self.obstacle_forecasts[key] = cached
        grid, positions = cached[2:]
        return np.column_stack([np.interp(times, grid, positions[:, axis]) for axis in (0, 1)])

    def dynamic_window(self, current_speed, current_turn_rate, allow_reverse=False):
        """Commands reachable from measured velocity within one control period."""
        speed_change = self.max_acceleration * self.control_period
        turn_change = self.max_turn_acceleration * self.control_period
        # Clip measurements to the modeled operating limits before sampling.
        minimum_limit = 0.0
        if allow_reverse or current_speed < 0.0:
            minimum_limit = -self.max_reverse_speed
        speed = float(np.clip(current_speed, minimum_limit, self.max_speed))
        turn_rate = float(np.clip(current_turn_rate, -self.max_turn_rate, self.max_turn_rate))
        minimum_speed = max(minimum_limit, speed - speed_change)
        maximum_speed = min(self.max_speed, speed + speed_change)
        minimum_turn = max(-self.max_turn_rate, turn_rate - turn_change)
        maximum_turn = min(self.max_turn_rate, turn_rate + turn_change)
        return minimum_speed, maximum_speed, minimum_turn, maximum_turn

    def integrate_velocity(self, velocity, acceleration, minimum, maximum, dt):
        """Return the bounded end velocity and integral over one time interval."""
        following = velocity + acceleration * dt
        following = max(minimum, min(maximum, following))
        ramp_time = dt
        if acceleration > 1e-9:
            ramp_time = (maximum - velocity) / acceleration
        elif acceleration < -1e-9:
            ramp_time = (minimum - velocity) / acceleration
        ramp_time = max(0.0, min(dt, ramp_time))
        distance = velocity * ramp_time + acceleration * ramp_time ** 2 / 2
        distance += following * (dt - ramp_time)
        return following, distance

    def predict_trajectory(self, pose, current_speed, current_turn_rate,
                           next_speed, next_turn_rate, allow_reverse=False):
        """Forecast bounded acceleration for every candidate, forward or reverse.

        A sample specifies the velocity command for the next control period.
        Continue its inferred acceleration in the forecast, within speed and
        turn limits. Execute only the first command, then measure and replan.
        Rows contain x, y, yaw, forward speed, and turn rate.
        """
        minimum_speed = 0.0
        if allow_reverse or current_speed < 0.0:
            minimum_speed = -self.max_reverse_speed
        maximum_speed = self.max_speed
        if not allow_reverse and current_speed < 0.0 and next_speed <= 0.0:
            # Model braking an existing retreat to rest before normal driving.
            maximum_speed = 0.0

        speed = max(minimum_speed, min(maximum_speed, current_speed))
        turn_rate = max(-self.max_turn_rate, min(self.max_turn_rate, current_turn_rate))
        acceleration = (next_speed - speed) / self.control_period
        acceleration = max(-self.max_acceleration, min(self.max_acceleration, acceleration))
        turn_acceleration = (next_turn_rate - turn_rate) / self.control_period
        turn_acceleration = max(-self.max_turn_acceleration,
                                min(self.max_turn_acceleration, turn_acceleration))
        x, y, yaw = pose
        trajectory = [(x, y, yaw, speed, turn_rate)]
        elapsed = 0.0
        while elapsed < self.prediction_time - 1e-9:
            dt = min(self.prediction_step, self.prediction_time - elapsed)
            following_speed, distance = self.integrate_velocity(
                speed, acceleration, minimum_speed, maximum_speed, dt
            )
            following_turn, yaw_change = self.integrate_velocity(
                turn_rate, turn_acceleration, -self.max_turn_rate, self.max_turn_rate, dt
            )
            half_turn = yaw_change / 2
            # Exact for a constant-speed arc; a midpoint approximation when
            # linear and angular speeds ramp differently within this short step.
            if abs(half_turn) > 1e-9:
                distance *= math.sin(half_turn) / half_turn
            middle_yaw = yaw + half_turn
            x += distance * math.cos(middle_yaw)
            y += distance * math.sin(middle_yaw)
            yaw += yaw_change
            speed = following_speed
            turn_rate = following_turn
            trajectory.append((x, y, yaw, speed, turn_rate))
            elapsed += dt
        return np.array(trajectory)

    def heading_score(self, trajectory, target):
        """0..1: progress toward the waypoint, with 0.5 for no progress.

        Heading here means target-directed progress, not final orientation.
        Normalize by the maximum travel distance within the prediction horizon.
        """
        target = np.asarray(target)
        initial_distance = np.linalg.norm(trajectory[0, :2] - target)
        final_distance = np.linalg.norm(trajectory[-1, :2] - target)
        progress = initial_distance - final_distance
        maximum_travel = self.max_speed * self.prediction_time
        score = 0.5 + 0.5 * progress / maximum_travel
        return float(np.clip(score, 0.0, 1.0))

    def speed_score(self, speed, allow_reverse=False):
        """Reward motion in either escape direction during a front threat."""
        if allow_reverse:
            speed = abs(speed)
        return float(np.clip(speed / self.max_speed, 0.0, 1.0))

    def clearance_score(self, clearance):
        """0..1: minimum remaining clearance, beyond footprint and margin."""
        return float(np.clip(clearance / self.clearance_cap, 0.0, 1.0))

    def directional_clearance_score(self, trajectory, obstacle_points, wall_centers,
                                    tile_size, moving_obstacles=()):
        """Average directional clearance, emphasizing the robot's front.

        Each angular sector uses its closest obstacle, so adding distant objects
        cannot hide a close object in that sector. Collision rejection remains
        a separate minimum-clearance check.
        """
        angles = np.arange(self.clearance_sectors) * 2 * math.pi / self.clearance_sectors
        weights = 1.0 + (self.front_clearance_weight - 1.0) * np.maximum(np.cos(angles), 0.0) ** 2
        positions = trajectory[:, :2]
        offsets = []
        radii = []
        if len(obstacle_points):
            offsets.append(obstacle_points[None, :, :] - positions[:, None, :])
            radii.extend([0.0] * len(obstacle_points))
        if len(wall_centers):
            closest = np.clip(positions[:, None, :], wall_centers - tile_size / 2,
                              wall_centers + tile_size / 2)
            offsets.append(closest - positions[:, None, :])
            radii.extend([0.0] * len(wall_centers))
        times = np.minimum(np.arange(len(trajectory)) * self.prediction_step, self.prediction_time)
        for obstacle in moving_obstacles:
            center, velocity, radius = obstacle
            predicted = self.obstacle_positions(obstacle, times, wall_centers, tile_size)
            offsets.append((predicted - positions)[:, None, :])
            radii.append(radius)
        if not offsets:
            return 1.0
        offsets = np.concatenate(offsets, axis=1)
        radii = np.asarray(radii)
        distances = np.linalg.norm(offsets, axis=2)
        bearings = np.arctan2(offsets[:, :, 1], offsets[:, :, 0]) - trajectory[:, 2, None]
        differences = angles - bearings[:, :, None]
        differences = np.arctan2(np.sin(differences), np.cos(differences))
        half_widths = np.arcsin(np.minimum(1.0, (radii + self.robot_radius) / np.maximum(distances, 1e-9)))
        covered = np.abs(differences) <= half_widths[:, :, None] + math.pi / self.clearance_sectors
        gaps = distances - radii - self.robot_radius - self.safety_margin
        scores = np.clip(gaps / self.clearance_cap, 0.0, 1.0)
        sectors = np.min(np.where(covered, scores[:, :, None], 1.0), axis=1)
        return float(np.mean(sectors @ weights / weights.sum()))

    def minimum_clearance(self, trajectory, obstacle_points, wall_centers, tile_size,
                          moving_obstacles=(), duration=None, time_offset=0.0):
        """Minimum clearance from sampled robot centers to points and wall boxes."""
        positions = trajectory[:, :2]
        minimum = float("inf")

        if len(obstacle_points) > 0:
            differences = positions[:, None, :] - obstacle_points[None, :, :]
            distances = np.linalg.norm(differences, axis=2)
            minimum = min(minimum, float(distances.min()))

        if len(wall_centers) > 0:
            # Exact point-to-axis-aligned-box distance for each wall tile.
            offsets = np.abs(positions[:, None, :] - wall_centers[None, :, :])
            outside = np.maximum(offsets - tile_size / 2, 0.0)
            distances = np.linalg.norm(outside, axis=2)
            minimum = min(minimum, float(distances.min()))

        # An extra half-step distance covers gaps between trajectory samples.
        sampling_margin = self.max_speed * self.prediction_step / 2
        clearance = minimum - self.robot_radius - self.safety_margin - sampling_margin
        for obstacle in moving_obstacles:
            _, moving_clearance = self.moving_obstacle_clearance(
                trajectory, obstacle, duration, wall_centers, tile_size, time_offset
            )
            clearance = min(clearance, moving_clearance)
        return clearance

    def moving_obstacle_clearance(self, trajectory, obstacle, duration=None,
                                  wall_centers=(), tile_size=2.0, time_offset=0.0):
        """Return sampled gaps and minimum swept gap beyond the normal margin."""
        center, velocity, radius = obstacle
        if duration is None:
            duration = self.prediction_time
        times = np.minimum(np.arange(len(trajectory)) * self.prediction_step, duration)
        times += time_offset
        predicted = self.obstacle_positions(obstacle, times, wall_centers, tile_size)
        relative = trajectory[:, :2] - predicted
        distances = np.linalg.norm(relative, axis=1)
        minimum = float(distances.min())
        if len(trajectory) > 1:
            # Check between samples as well as at the sampled poses.
            starts = relative[:-1]
            steps = np.diff(relative, axis=0)
            squared_lengths = np.sum(steps * steps, axis=1)
            fractions = -np.sum(starts * steps, axis=1) / np.maximum(squared_lengths, 1e-12)
            fractions = np.clip(fractions, 0.0, 1.0)
            closest = starts + fractions[:, None] * steps
            minimum = min(minimum, float(np.linalg.norm(closest, axis=1).min()))
        required = radius + self.robot_radius + self.safety_margin
        required += self.max_speed * self.prediction_step / 2
        return distances - required, minimum - required

    def recovery_is_clear(self, trajectory, braking, obstacle_points, wall_centers,
                          tile_size, moving_obstacles):
        """Allow only a separating escape through a moving object's safety margin.

        Static clearance stays unchanged. Estimated obstacle footprints and the
        sampling pad must remain disjoint throughout. An escape must restore
        normal clearance and improve on braking, for every margin it enters.
        """
        if not self.trajectory_is_clear(trajectory, obstacle_points, wall_centers, tile_size):
            return False
        recovering = False
        for obstacle in moving_obstacles:
            gaps, minimum = self.moving_obstacle_clearance(
                trajectory, obstacle, wall_centers=wall_centers, tile_size=tile_size
            )
            if minimum > 0.0:
                continue
            recovering = True
            if minimum + self.safety_margin <= 0.0:
                return False
            baseline, baseline_minimum = self.moving_obstacle_clearance(
                braking, obstacle, wall_centers=wall_centers, tile_size=tile_size
            )
            if minimum < baseline_minimum - 1e-6:
                return False
            if gaps[-1] <= max(gaps[0], 0.0) + 0.02:
                return False
            if np.mean(gaps - baseline) <= 0.02:
                return False
        return recovering

    def recovery_command(self, pose, current_speed, current_turn_rate, obstacle_points,
                         wall_centers, tile_size, speed_weight, clearance_weight,
                         moving_obstacles):
        """If normal DWA has no candidate, compare safe escapes with stopping."""
        lower_v, upper_v, lower_w, upper_w = self.dynamic_window(
            current_speed, current_turn_rate, allow_reverse=True
        )
        braking = self.predict_braking((*pose, current_speed, current_turn_rate))
        steps = math.ceil(self.prediction_time / self.prediction_step) + 1
        if len(braking) < steps:
            braking = np.concatenate((braking, np.repeat(braking[-1:], steps - len(braking), axis=0)))
        braking = braking[:steps]
        best_score = -float("inf")
        command = (0.0, 0.0)
        for speed in np.linspace(lower_v, upper_v, self.speed_samples):
            for turn in np.linspace(lower_w, upper_w, self.turn_samples):
                trajectory = self.predict_trajectory(
                    pose, current_speed, current_turn_rate, speed, turn, allow_reverse=True
                )
                if not self.recovery_is_clear(
                    trajectory, braking, obstacle_points, wall_centers, tile_size, moving_obstacles
                ):
                    continue
                if not self.has_braking_room(
                    trajectory, obstacle_points, wall_centers, tile_size, moving_obstacles
                ):
                    continue
                # The same three terms: suppress target progress during escape.
                velocity = self.speed_score(trajectory[-1, 3], allow_reverse=True)
                clearance = self.directional_clearance_score(
                    trajectory, obstacle_points, wall_centers, tile_size, moving_obstacles
                )
                score = speed_weight * velocity + clearance_weight * clearance
                if score > best_score:
                    best_score = score
                    command = (float(speed), float(turn))
                    self.last_scores = {
                        "heading": 0.0, "speed": velocity,
                        "clearance": clearance, "total": score,
                    }
        return command

    def trajectory_is_clear(self, trajectory, obstacle_points, wall_centers, tile_size,
                            moving_obstacles=()):
        """Require clearance, with a separating recovery from sampling padding.

        A measured pose can sit just inside the extra half-step sampling pad.
        Permit recovery only near that pad, keeping the main footprint/safety
        margin throughout and ending farther into clear space.
        Moving-obstacle clearance is never relaxed.
        """
        clearance = self.minimum_clearance(
            trajectory, obstacle_points, wall_centers, tile_size, moving_obstacles
        )
        if clearance > 0.0:
            return True
        initial_static = self.minimum_clearance(
            trajectory[:1], obstacle_points, wall_centers, tile_size
        )
        sampling_pad = self.max_speed * self.prediction_step / 2
        if not -sampling_pad < initial_static <= sampling_pad:
            return False
        if clearance <= -sampling_pad:
            return False
        final_static = self.minimum_clearance(
            trajectory[-1:], obstacle_points, wall_centers, tile_size
        )
        if final_static <= max(initial_static, 0.0) + sampling_pad:
            return False
        for obstacle in moving_obstacles:
            _, clearance = self.moving_obstacle_clearance(
                trajectory, obstacle, wall_centers=wall_centers, tile_size=tile_size
            )
            if clearance <= 0.0:
                return False
        return True

    def predict_braking(self, state):
        """Hold for one control period, then brake along the actual motion.

        Linear and angular velocity both ramp to zero. The stopping footprint
        extends along travel, so an obstacle beside the robot does not need
        the same extra gap as an obstacle in the stopping path.
        """
        x, y, yaw, speed, turn_rate = state
        trajectory = [(x, y, yaw, speed, turn_rate)]
        reaction_steps = math.ceil(self.control_period / self.prediction_step)
        stop_time = max(abs(speed) / self.max_acceleration,
                        abs(turn_rate) / self.max_turn_acceleration)
        braking_steps = math.ceil(stop_time / self.prediction_step)
        for step in range(reaction_steps + braking_steps):
            acceleration = 0.0
            turn_acceleration = 0.0
            if step >= reaction_steps:
                acceleration = -float(np.sign(speed)) * self.max_acceleration
                turn_acceleration = -float(np.sign(turn_rate)) * self.max_turn_acceleration
            following_speed, distance = self.integrate_velocity(
                speed, acceleration, min(speed, 0.0), max(speed, 0.0), self.prediction_step
            )
            following_turn, yaw_change = self.integrate_velocity(
                turn_rate, turn_acceleration, min(turn_rate, 0.0), max(turn_rate, 0.0), self.prediction_step
            )
            half_turn = yaw_change / 2
            if abs(half_turn) > 1e-9:
                distance *= math.sin(half_turn) / half_turn
            x += distance * math.cos(yaw + half_turn)
            y += distance * math.sin(yaw + half_turn)
            yaw += yaw_change
            speed, turn_rate = following_speed, following_turn
            trajectory.append((x, y, yaw, speed, turn_rate))
        return np.array(trajectory)

    def has_braking_room(self, trajectory, obstacle_points, wall_centers, tile_size,
                         moving_obstacles=()):
        """Check stopping geometry, without a blanket side/rear distance rule.

        All moving obstacles are checked over the main rollout. Extra stopping
        room is required for objects ahead in the direction of travel; a rear
        pursuer must not invalidate a forward escape by assuming we will stop.
        """
        state = trajectory[-1]
        if abs(state[3]) < 1e-8:
            return True
        travel = np.sign(state[3]) * np.array([math.cos(state[2]), math.sin(state[2])])
        forward_obstacles = []
        for obstacle in moving_obstacles:
            predicted = self.obstacle_positions(
                obstacle, [self.prediction_time], wall_centers, tile_size
            )[0]
            if np.dot(predicted - state[:2], travel) > 0.0:
                forward_obstacles.append(obstacle)
        braking = self.predict_braking(state)
        # Continue the same forecast into braking, including earlier bounces.
        duration = (len(braking) - 1) * self.prediction_step
        clearance = self.minimum_clearance(
            braking, obstacle_points, wall_centers, tile_size, forward_obstacles,
            duration=duration, time_offset=self.prediction_time,
        )
        return clearance > 0.0

    def front_obstacles(self, pose, obstacles):
        """Objects in the frontal cone; no hard-coded laser-index groups."""
        forward = np.array([math.cos(pose[2]), math.sin(pose[2])])
        result = []
        for obstacle in obstacles:
            offset = np.asarray(obstacle[0]) - np.asarray(pose[:2])
            distance = np.linalg.norm(offset)
            if distance > 1e-9 and np.dot(offset, forward) / distance >= math.cos(self.front_threat_angle):
                result.append(obstacle)
        return result

    def approaching_collision_time(self, pose, current_speed, obstacles,
                                   wall_centers=(), tile_size=2.0):
        """Earliest contact, including objects that approach after a wall bounce."""
        forward = np.array([math.cos(pose[2]), math.sin(pose[2])])
        earliest = float("inf")
        horizon = max(self.reverse_warning_time, self.early_retreat_warning_time)
        times = np.arange(0.0, horizon + self.prediction_step / 2, self.prediction_step)
        for obstacle in obstacles:
            center, velocity, radius = obstacle
            # Stationary objects alone must not enable retreat.
            if np.linalg.norm(velocity) < 0.01:
                continue
            predicted = self.obstacle_positions(obstacle, times, wall_centers, tile_size)
            required = self.robot_radius + self.safety_margin + radius
            for robot_speed in (0.0, current_speed):
                relative = predicted - np.asarray(pose[:2]) - times[:, None] * robot_speed * forward
                starts = relative[:-1]
                changes = np.diff(relative, axis=0)
                a = np.sum(changes * changes, axis=1)
                b = np.sum(starts * changes, axis=1)
                c = np.sum(starts * starts, axis=1) - required ** 2
                inside = c <= 0.0
                if np.any(inside):
                    earliest = min(earliest, float(times[:-1][inside].min()))
                discriminant = b * b - a * c
                fractions = (-b - np.sqrt(np.maximum(discriminant, 0.0))) / np.maximum(a, 1e-12)
                hits = (a > 1e-12) & (b < 0.0) & (discriminant >= 0.0)
                hits &= (fractions >= 0.0) & (fractions <= 1.0)
                if np.any(hits):
                    contacts = times[:-1][hits] + fractions[hits] * self.prediction_step
                    earliest = min(earliest, float(contacts.min()))
        return earliest

    def sides_are_blocked(self, pose, obstacle_points, wall_centers, tile_size,
                          moving_obstacles=()):
        """Probe footprint-sized curved openings on both sides of the front.

        These quarter-circle sweeps test available space, not executable wheel
        commands. Actual retreat candidates still use the acceleration-limited
        rollout and all normal trajectory and braking checks.
        """
        angles = np.linspace(0.0, math.pi / 2,
                             math.ceil(self.prediction_time / self.prediction_step) + 1)
        forward = np.array([math.cos(pose[2]), math.sin(pose[2])])
        left = np.array([-forward[1], forward[0]])
        for side in (-1, 1):
            sweep = np.zeros((len(angles), 5))
            sweep[:, :2] = np.asarray(pose[:2])
            sweep[:, :2] += self.side_escape_distance * np.sin(angles)[:, None] * forward
            sweep[:, :2] += side * self.side_escape_distance * (1 - np.cos(angles))[:, None] * left
            if self.minimum_clearance(
                sweep, obstacle_points, wall_centers, tile_size, moving_obstacles
            ) > 0.0:
                return False
        return True

    def select_command(self, pose, current_speed, current_turn_rate, target,
                       obstacle_points, wall_centers, tile_size,
                       heading_weight, speed_weight, clearance_weight,
                       moving_obstacles=()):
        """Reject unsafe candidates, then maximize heading + speed + clearance."""
        weights = (heading_weight, speed_weight, clearance_weight)
        for weight in weights:
            if not math.isfinite(weight) or weight < 0:
                raise ValueError("DWA weights must be finite and nonnegative")
        if sum(weights) == 0:
            raise ValueError("At least one DWA weight must be positive")

        self.obstacle_forecasts = {}
        frontal = self.front_obstacles(pose, moving_obstacles)
        contact_time = self.approaching_collision_time(
            pose, current_speed, frontal, wall_centers, tile_size
        )
        # Use the obstacle's approach to a waiting robot for early retreat.
        # Otherwise braking itself can raise TTC and repeatedly cancel retreat.
        waiting_contact_time = self.approaching_collision_time(
            pose, 0.0, frontal, wall_centers, tile_size
        )
        early_retreat = False
        if waiting_contact_time < self.early_retreat_warning_time:
            early_retreat = self.sides_are_blocked(
                pose, obstacle_points, wall_centers, tile_size, moving_obstacles
            )
        allow_reverse = early_retreat or contact_time < self.reverse_warning_time
        # Side/rear approaches retain path progress and forward-speed rewards.
        # A front threat enables retreat and rewards safe reverse motion too.
        heading_scale = 1.0
        if allow_reverse:
            heading_scale = 0.0
        lower_v, upper_v, lower_w, upper_w = self.dynamic_window(
            current_speed, current_turn_rate, allow_reverse
        )
        speeds = np.linspace(lower_v, upper_v, self.speed_samples)
        if not allow_reverse and current_speed < 0.0:
            # Brake an existing retreat rather than accelerating backward again.
            speeds = np.array([upper_v])
        if lower_v <= 0.0 <= upper_v:
            speeds = np.unique(np.append(speeds, 0.0))
        turn_rates = np.linspace(lower_w, upper_w, self.turn_samples)
        # Include straight motion whenever it is inside the reachable window.
        if lower_w <= 0.0 <= upper_w:
            turn_rates = np.unique(np.append(turn_rates, 0.0))

        best_score = -float("inf")
        best_command = (0.0, 0.0)
        retreat_score = -float("inf")
        retreat_command = None
        retreat_scores = None
        self.last_scores = None
        for speed in speeds:
            for turn_rate in turn_rates:
                trajectory = self.predict_trajectory(
                    pose, current_speed, current_turn_rate, speed, turn_rate, allow_reverse
                )
                if not self.trajectory_is_clear(
                    trajectory, obstacle_points, wall_centers, tile_size, moving_obstacles
                ):
                    continue
                if not self.has_braking_room(
                    trajectory, obstacle_points, wall_centers, tile_size, moving_obstacles
                ):
                    continue

                heading = heading_scale * self.heading_score(trajectory, target)
                velocity = self.speed_score(speed, allow_reverse)
                if early_retreat:
                    # Reward predicted backward motion, not the forward speed
                    # remaining while braking into a retreat.
                    velocity = self.speed_score(-trajectory[-1, 3])
                safety = self.directional_clearance_score(
                    trajectory, obstacle_points, wall_centers, tile_size, moving_obstacles
                )
                score = heading_weight * heading
                score += speed_weight * velocity
                score += clearance_weight * safety

                scores = {
                    "heading": heading, "speed": velocity,
                    "clearance": safety, "total": score,
                }
                if early_retreat and trajectory[-1, 3] < -1e-6:
                    if score > retreat_score:
                        retreat_score = score
                        retreat_command = (float(speed), float(turn_rate))
                        retreat_scores = scores

                if score > best_score:
                    best_score = score
                    best_command = (float(speed), float(turn_rate))
                    self.last_scores = scores

        if retreat_command is not None:
            self.last_scores = retreat_scores
            return retreat_command

        # A continuous roadmap edge can start behind the robot. Progress-only
        # scoring cannot reward rotating on the spot, so explicitly align with
        # that edge when translation has stopped and no moving threat is active.
        if not allow_reverse and abs(current_speed) < 0.03:
            direction = np.asarray(target) - np.asarray(pose[:2])
            error = math.atan2(direction[1], direction[0]) - pose[2]
            error = math.atan2(math.sin(error), math.cos(error))
            if np.linalg.norm(direction) > 0.1 and abs(error) > math.pi / 2:
                turn = float(np.clip(error, lower_w, upper_w))
                trajectory = self.predict_trajectory(
                    pose, current_speed, current_turn_rate, 0.0, turn
                )
                if self.trajectory_is_clear(
                    trajectory, obstacle_points, wall_centers, tile_size, moving_obstacles
                ) and self.has_braking_room(
                    trajectory, obstacle_points, wall_centers, tile_size, moving_obstacles
                ):
                    safety = self.directional_clearance_score(
                        trajectory, obstacle_points, wall_centers, tile_size, moving_obstacles
                    )
                    heading = self.heading_score(trajectory, target)
                    self.last_scores = {
                        "heading": heading, "speed": 0.0, "clearance": safety,
                        "total": heading_weight * heading + clearance_weight * safety,
                    }
                    return 0.0, turn

        if self.last_scores is None and moving_obstacles:
            return self.recovery_command(
                pose, current_speed, current_turn_rate, obstacle_points,
                wall_centers, tile_size, speed_weight, clearance_weight, moving_obstacles
            )
        # No admissible trajectory: request a stop. Physical braking is not instant.
        return best_command
