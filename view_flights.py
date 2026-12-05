"""Play saved AE352 flights in the shared Drone Lab styled MuJoCo viewer."""

import argparse
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from visualize_mujoco import apply_state, load_scene, run_viewer, save_snapshot


FOLDER = Path(__file__).resolve().parent
FLIGHTS = {
    "1": ("120-second hover", "hover_trajectory.npz"),
    "2": ("Circular flight", "circle_trajectory.npz"),
    "3": ("Takeoff, turn, and landing", "maneuver_trajectory.npz"),
}


@dataclass
class RecordedFlight:
    """Expose saved samples through the same interface as the live ODE solution."""

    t: np.ndarray
    states: np.ndarray

    def sol(self, time_s):
        return np.array([np.interp(time_s, self.t, row) for row in self.states])


def load_flight(path):
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(f"{path.name} was not found. Run its simulation first.")
    with np.load(path, allow_pickle=False) as trajectory:
        if "model_id" not in trajectory or trajectory["model_id"].item() != "f450-symmetric-v1":
            raise ValueError("Old X2 trajectory; regenerate with validate_f450.py first.")
        times = np.asarray(trajectory["time"], dtype=float)
        states = np.asarray(trajectory["state"], dtype=float)
    if times.ndim != 1 or len(times) < 2:
        raise ValueError("Trajectory must contain at least two time samples.")
    if states.shape != (16, len(times)):
        raise ValueError("Trajectory must contain 16 states at each time.")
    if not np.all(np.isfinite(times)) or not np.all(np.isfinite(states)):
        raise ValueError("Trajectory times and states must be finite.")
    if np.any(np.diff(times) <= 0):
        raise ValueError("Trajectory times must be strictly increasing.")
    # Playback and replay start at zero, even for recordings with an offset.
    return RecordedFlight(times - times[0], states)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--flight", choices=FLIGHTS, help="1: hover, 2: circle, 3: maneuver")
    parser.add_argument("--speed", type=float, help="Playback speed (default: 4x)")
    parser.add_argument("--show-ui", action="store_true", help="Show MuJoCo's advanced side panels")
    parser.add_argument("--snapshot", type=Path, help="Save a scene PNG instead of opening the GUI")
    parser.add_argument("--snapshot-time", type=float, default=0.0, help="Flight time for the PNG")
    args = parser.parse_args(argv)

    choice = args.flight
    if choice is None:
        for key, (name, _) in FLIGHTS.items():
            print(f"{key}. {name}")
        choice = input("Select a flight (1, 2, or 3): ").strip()
    if choice not in FLIGHTS:
        parser.error("Please select 1, 2, or 3.")

    playback_speed = args.speed
    if playback_speed is None and not args.snapshot:
        speed_text = input("Playback speed (press Enter for 4x): ").strip()
        try:
            playback_speed = float(speed_text) if speed_text else 4.0
        except ValueError:
            parser.error("Playback speed must be a positive, finite number.")
    if playback_speed is not None and (not np.isfinite(playback_speed) or playback_speed <= 0):
        parser.error("Playback speed must be positive and finite.")

    flight_name, filename = FLIGHTS[choice]
    solution = load_flight(FOLDER / filename)
    if args.snapshot and (
        not np.isfinite(args.snapshot_time)
        or not 0 <= args.snapshot_time <= solution.t[-1]
    ):
        parser.error("--snapshot-time must be between zero and the flight duration")

    model, data = load_scene()
    if args.snapshot:
        apply_state(model, data, solution.sol(args.snapshot_time), args.snapshot_time)
        save_snapshot(model, data, args.snapshot)
    else:
        print(f"Playing {flight_name} at {playback_speed:g}x speed")
        apply_state(model, data, solution.sol(0.0), 0.0)
        run_viewer(
            model, data, solution, playback_speed, args.show_ui,
            control="Altitude PID" if choice == "1" else "Position + attitude",
            command=flight_name,
            target_height=1.0 if choice in ("1", "2") else None,
        )


if __name__ == "__main__":
    main()
