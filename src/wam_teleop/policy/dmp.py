"""Fit and run a discrete seven-joint DMP with shared movement phase."""

from dataclasses import dataclass

import numpy as np


DOF = 7
ALPHA = 25.0
BETA = ALPHA / 4.0
PHASE_DECAY = 4.0
MODEL_VERSION = 1


def features(progress, centers, widths):
    phase = np.exp(-PHASE_DECAY * np.asarray(progress))[..., None]
    log_activation = -widths * (phase - centers) ** 2
    activation = np.exp(log_activation - log_activation.max(axis=-1, keepdims=True))
    return phase * activation / activation.sum(axis=-1, keepdims=True)


@dataclass
class DMP:
    start: np.ndarray
    goal: np.ndarray
    duration: float
    centers: np.ndarray
    widths: np.ndarray
    weights: np.ndarray

    @classmethod
    def fit(cls, trajectories, durations, basis_count):
        # Use normalized time so demonstrations of different lengths share one phase.
        samples = trajectories.shape[1]
        progress = np.linspace(0, 1, samples)
        centers = np.exp(-PHASE_DECAY * np.linspace(0, 1, basis_count))
        spacing = np.diff(centers)
        widths = 1 / np.append(spacing, spacing[-1]) ** 2
        design = features(progress, centers, widths)
        velocity = np.gradient(trajectories, progress, axis=1, edge_order=2)
        acceleration = np.gradient(velocity, progress, axis=1, edge_order=2)
        goals = trajectories[:, -1, :]
        forcing = acceleration - ALPHA * (BETA * (goals[:, None, :] - trajectories) - velocity)
        # A small ridge term stabilizes the fit across overlapping basis functions.
        system = np.vstack((design, 0.01 * np.eye(basis_count)))
        targets = np.vstack((forcing.mean(axis=0), np.zeros((basis_count, DOF))))
        weights = np.linalg.lstsq(system, targets, rcond=None)[0]
        return cls(trajectories[:, 0, :].mean(axis=0), goals.mean(axis=0),
                   float(np.median(durations)), centers, widths, weights)

    def save(self, path):
        with path.open("wb") as stream:
            np.savez_compressed(stream, version=MODEL_VERSION, start=self.start, goal=self.goal,
                                duration=self.duration, centers=self.centers, widths=self.widths,
                                weights=self.weights)

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as data:
            if data["version"].item() != MODEL_VERSION:
                raise ValueError("unsupported DMP model version")
            model = cls(data["start"], data["goal"], float(data["duration"].item()),
                        data["centers"], data["widths"], data["weights"])
        arrays = (model.start, model.goal, model.centers, model.widths, model.weights)
        if (model.centers.ndim != 1 or model.centers.size < 2
                or model.widths.shape != model.centers.shape
                or model.start.shape != (DOF,) or model.goal.shape != (DOF,)
                or model.weights.shape != (model.centers.size, DOF)
                or not all(np.all(np.isfinite(a)) for a in arrays)
                or not np.all(model.widths > 0)
                or not np.isfinite(model.duration) or model.duration <= 0):
            raise ValueError("invalid DMP model parameters")
        return model


class Rollout:
    def __init__(self, model, measured_position, measured_velocity, duration):
        self.model = model
        self.duration = duration
        self.position = measured_position.copy()
        self.velocity = measured_velocity * duration  # derivative in normalized time
        self.progress = 0.0

    @property
    def finished(self):
        return self.progress >= 1.5

    def step(self, dt):
        end = min(self.progress + dt / self.duration, 1.5)
        advance = end - self.progress
        if advance <= 0:
            return self.position
        count = max(1, int(np.ceil(advance / 0.002)))
        step = advance / count
        for index in range(count):
            phase = self.progress + (index + 0.5) * step
            # Fade the learned force after the demonstrated segment and let the goal settle.
            fade = np.clip(1 - 20 * (phase - 1), 0, 1)
            force = fade * (features(phase, self.model.centers, self.model.widths) @ self.model.weights)
            acceleration = ALPHA * (BETA * (self.model.goal - self.position) - self.velocity) + force
            mid_velocity = self.velocity + 0.5 * step * acceleration
            mid_position = self.position + 0.5 * step * self.velocity
            self.velocity += step * (ALPHA * (BETA * (self.model.goal - mid_position) - mid_velocity) + force)
            self.position += step * mid_velocity
        self.progress = end
        return self.position
