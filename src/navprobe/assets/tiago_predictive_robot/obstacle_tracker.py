"""Small range-only tracker: cluster hits and estimate world-space velocity."""

from dataclasses import dataclass

import numpy as np

from .obstacle_motion import predict_motion


@dataclass
class ObstacleTrack:
    position: np.ndarray
    velocity: np.ndarray
    radius: float
    time: float


class ObstacleTracker:
    def __init__(self, wall_centers, tile_size):
        self.wall_centers = wall_centers
        self.tile_size = tile_size
        self.cluster_distance = 0.65  # m between neighboring surface hits
        self.match_distance = 0.65  # m; allows changes in visible surface
        self.max_obstacle_speed = 1.5  # m/s; reject implausible associations
        self.memory_time = 0.4  # s; briefly retain objects between beams
        self.minimum_radius = 0.25  # m; hits observe surfaces, not object centers
        self.obstacle_radius = 0.35  # m; known project cylinder radius
        self.tracks = []

    def fit_disk(self, points, observer_position):
        """Fit a known-size cylinder; keep the old estimate for ambiguous hits."""
        points = np.asarray(points)
        center = np.mean(points, axis=0)
        extent = np.linalg.norm(points - center, axis=1).max()
        fallback = (center, float(extent + self.minimum_radius))
        if len(points) < 2:
            return fallback

        # The farthest two hits form a chord of the cylinder's cross-section.
        distances = np.sum((points[:, None] - points[None, :]) ** 2, axis=2)
        first, last = np.unravel_index(np.argmax(distances), distances.shape)
        chord = points[last] - points[first]
        length = np.linalg.norm(chord)
        radius = self.obstacle_radius
        if length <= 0.01 or length > 2 * radius:
            return fallback

        midpoint = (points[first] + points[last]) / 2
        normal = np.array([-chord[1], chord[0]]) / length
        depth = np.sqrt(max(0.0, radius ** 2 - length ** 2 / 4))
        center = midpoint + depth * normal
        other_center = midpoint - depth * normal
        # The measured surface faces the robot; the center is behind it.
        if np.linalg.norm(other_center - observer_position) > np.linalg.norm(center - observer_position):
            center = other_center
        residuals = np.abs(np.linalg.norm(points - center, axis=1) - radius)
        if residuals.max() > 0.03:
            return fallback
        return center, radius

    def detections(self, points, observer_position=(0.0, 0.0)):
        """Discard mapped wall hits, then group connected nearby range hits."""
        remaining = []
        for point in points:
            if len(self.wall_centers) > 0:
                offsets = np.abs(self.wall_centers - point)
                outside = np.maximum(offsets - self.tile_size / 2, 0.0)
                if np.linalg.norm(outside, axis=1).min() < 0.08:
                    continue
            remaining.append(point)

        detections = []
        while remaining:
            cluster = [remaining.pop()]
            index = 0
            while index < len(cluster):
                for candidate in remaining[:]:
                    if np.linalg.norm(candidate - cluster[index]) <= self.cluster_distance:
                        cluster.append(candidate)
                        # Arrays cannot be removed by value comparison.
                        remaining = [point for point in remaining if point is not candidate]
                index += 1
            center, radius = self.fit_disk(cluster, observer_position)
            detections.append((center, radius))
        return detections

    def update(self, time, points, observer_position=(0.0, 0.0)):
        """Greedy one-to-one matching; no simulator obstacle state is used."""
        detections = self.detections(points, observer_position)
        old_tracks = []
        for track in self.tracks:
            if 0 < time - track.time <= self.memory_time:
                old_tracks.append(track)

        predictions = []
        for track in old_tracks:
            positions, velocities = predict_motion(
                track.position, track.velocity, [time - track.time],
                self.wall_centers, self.tile_size
            )
            predictions.append((positions[0], velocities[0]))

        pairs = []
        for detection_index, (position, radius) in enumerate(detections):
            for track_index, track in enumerate(old_tracks):
                dt = time - track.time
                predicted = predictions[track_index][0]
                distance = np.linalg.norm(position - predicted)
                if distance <= self.match_distance + self.max_obstacle_speed * dt:
                    pairs.append((float(distance), detection_index, track_index))
        pairs.sort()
        matches = {}
        used_tracks = set()
        for distance, detection_index, track_index in pairs:
            if detection_index not in matches and track_index not in used_tracks:
                matches[detection_index] = track_index
                used_tracks.add(track_index)

        tracks = []
        for index, (position, radius) in enumerate(detections):
            velocity = np.zeros(2)
            if index in matches:
                previous = old_tracks[matches[index]]
                predicted_position, predicted_velocity = predictions[matches[index]]
                # Correct the wall-aware prediction with the new measurement.
                # A forecast reversal must not be averaged with the old direction.
                measured = predicted_velocity + (position - predicted_position) / (time - previous.time)
                speed = np.linalg.norm(measured)
                if speed <= self.max_obstacle_speed:
                    velocity = 0.5 * predicted_velocity + 0.5 * measured
                else:
                    velocity = predicted_velocity.copy()
            tracks.append(ObstacleTrack(position, velocity, radius, time))
        for index, track in enumerate(old_tracks):
            if index not in used_tracks:
                tracks.append(track)
        self.tracks = tracks

        obstacles = []
        for track in tracks:
            age = time - track.time
            positions, velocities = predict_motion(
                track.position, track.velocity, [age], self.wall_centers, self.tile_size
            )
            obstacles.append((positions[0], velocities[0], track.radius))
        return obstacles
