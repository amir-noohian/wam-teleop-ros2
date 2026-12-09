"""Train a joint-space DMP from recorded follower state and export an NPZ model."""

import argparse
import csv
from pathlib import Path

import numpy as np

from .dmp import DMP, DOF, Rollout


POSITION_COLUMNS = [f"follower_jp_{joint}" for joint in range(1, DOF + 1)]


def load_demo(path, start, end):
    if path.is_dir():
        path = path / "state.csv"
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        columns = ["t_ns", *POSITION_COLUMNS]
        if not set(columns).issubset(reader.fieldnames or ()):
            raise ValueError(f"{path} is missing t_ns or follower joint-position columns")
        data = np.array([[float(row[name]) for name in columns] for row in reader])
    if len(data) < 10 or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError(f"{path} needs at least 10 finite samples with increasing timestamps")
    time = data[:, 0] * 1e-9
    selected = (time >= start) & (time <= end)
    time, positions = time[selected], data[selected, 1:]
    if len(time) < 10 or time[-1] - time[0] < 0.1:
        raise ValueError(f"{path} needs at least 10 samples spanning 0.1 seconds in the selected window")
    return time - time[0], positions


def resample(time, positions, samples, smoothing_seconds):
    grid = np.linspace(0, time[-1], samples)
    uniform = np.column_stack([np.interp(grid, time, joint) for joint in positions.T])
    sigma = smoothing_seconds / grid[1]
    if sigma < 0.5:
        return uniform
    radius = min(samples - 1, int(np.ceil(3 * sigma)))
    kernel = np.exp(-0.5 * (np.arange(-radius, radius + 1) / sigma) ** 2)
    kernel /= kernel.sum()
    padded = np.pad(uniform, ((radius, radius), (0, 0)), mode="edge")
    return np.column_stack([np.convolve(joint, kernel, mode="valid") for joint in padded.T])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("demonstrations", nargs="+", type=Path, help="episode directories or state.csv files")
    parser.add_argument("--output", required=True, type=Path, help="output model (.npz)")
    parser.add_argument("--start", type=float, default=0.0, help="window start in seconds from episode start")
    parser.add_argument("--end", type=float, help="window end in seconds from episode start")
    parser.add_argument("--basis", type=int, default=100, help="basis functions per joint")
    parser.add_argument("--smooth", type=float, default=0.04, help="Gaussian smoothing sigma in seconds")
    args = parser.parse_args()
    if (not np.isfinite(args.start) or args.start < 0
            or (args.end is not None and (not np.isfinite(args.end) or args.end <= args.start))
            or not 2 <= args.basis <= 500 or not np.isfinite(args.smooth) or args.smooth < 0):
        parser.error("expected 0 <= start < end, 2 to 500 basis functions, and nonnegative smoothing")
    try:
        end = args.end if args.end is not None else np.inf
        demos = [load_demo(path, args.start, end) for path in args.demonstrations]
        durations = [time[-1] for time, _ in demos]
        samples = min(20001, max(4 * args.basis, int(200 * max(durations)) + 1))
        trajectories = np.array([resample(time, pos, samples, args.smooth) for time, pos in demos])
        model = DMP.fit(trajectories, durations, args.basis)
        # Measure the fitted rollout against the mean resampled demonstration.
        rollout = Rollout(model, model.start, np.zeros(DOF), model.duration)
        dt = model.duration / (samples - 1)
        predicted = np.array([model.start, *(rollout.step(dt).copy() for _ in range(samples - 1))])
        rmse = np.sqrt(np.mean((predicted - trajectories.mean(axis=0)) ** 2, axis=0))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        model.save(args.output)
    except (OSError, ValueError, TypeError, np.linalg.LinAlgError) as exc:
        parser.exit(1, f"Training failed: {exc}\n")
    print(f"Saved {args.output} from {len(demos)} demonstration(s), duration {model.duration:.2f} s")
    print("Joint rollout RMSE (rad)", np.round(rmse, 4))


if __name__ == "__main__":
    main()
