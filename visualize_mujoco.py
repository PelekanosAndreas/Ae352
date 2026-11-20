"""Shared Drone Lab styled viewer for AE352 flight trajectories.

Run: python visualize_mujoco.py
Space pauses, R replays, C resets the camera, and [ / ] change playback speed.
MuJoCo only displays the trajectory; state_derivative still computes the flight.
"""

import argparse
from dataclasses import dataclass
from pathlib import Path
from queue import Empty, SimpleQueue
import time

import mujoco
import mujoco.viewer
import numpy as np
from scipy.spatial.transform import Rotation

from parameters import mass, gravity, kf, kq, rotor_inertia
from takeoff import takeoff_controller, simulate as simulate_takeoff_flight
from parameters import rotor_spin_signs, airframe


SCENE_PATH = Path(__file__).resolve().parent / "skydio_x2" / "x2_visual.xml"
FRAME_RATE = 60
PLAYBACK_SPEEDS = (0.25, 0.5, 1.0, 2.0, 4.0)
CAMERA_DISTANCE = 1.65  # Drone Lab's close framing, scaled for the X2.
# Slow the displayed blades so their motion is readable at 60 FPS. This never
# changes rotor speeds, thrust, torque, or the ODE solution.
PROPELLER_VISUAL_SPEED = 0.04
PROPELLER_DIRECTIONS = rotor_spin_signs.copy()
PROPELLER_INITIAL_ANGLES = np.array([0.0, np.pi / 2, 0.0, np.pi / 2])


def controller(t, state, altitude_bias=0.0):
    return takeoff_controller(t, state, altitude_bias)


def simulate_takeoff(duration=12.0):
    return simulate_takeoff_flight(duration=duration, sample_rate=25)


@dataclass
class Playback:
    duration: float
    time_s: float = 0.0
    speed: float = 1.0
    paused: bool = False

    @property
    def status(self):
        if self.time_s >= self.duration:
            return "FINISHED"
        return "PAUSED" if self.paused else "RUNNING"

    def advance(self, elapsed):
        if not self.paused:
            self.time_s = min(self.duration, self.time_s + max(elapsed, 0.0) * self.speed)

    def restart(self):
        self.time_s = 0.0
        self.paused = False

    def change_speed(self, direction):
        # Saved-flight playback also accepts speeds between or beyond the presets.
        if direction < 0:
            slower = [speed for speed in PLAYBACK_SPEEDS if speed < self.speed]
            if slower:
                self.speed = slower[-1]
        elif direction > 0:
            faster = [speed for speed in PLAYBACK_SPEEDS if speed > self.speed]
            if faster:
                self.speed = faster[0]


def load_scene():
    model = mujoco.MjModel.from_xml_path(str(SCENE_PATH))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


class PropellerAnimation:
    def __init__(self):
        self.reset()

    def reset(self):
        self.angles = PROPELLER_INITIAL_ANGLES.copy()

    def advance(self, elapsed, rotor_speeds):
        self.angles = np.remainder(
            self.angles + max(0.0, elapsed) * np.maximum(rotor_speeds, 0.0)
            * PROPELLER_VISUAL_SPEED * PROPELLER_DIRECTIONS,
            2 * np.pi,
        )


def display_options():
    options = mujoco.MjvOption()
    options.geomgroup[2] = 1  # Textured aircraft mesh.
    options.geomgroup[3] = 0  # Collision boxes/ellipsoids are not aircraft skin.
    options.sitegroup[:] = 0
    return options


def reset_camera(camera, position):
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.distance = CAMERA_DISTANCE
    camera.azimuth = 45
    camera.elevation = -15
    camera.lookat[:] = position


def apply_state(model, data, state, sim_time, propeller_angles=None):
    attitude = Rotation.from_euler("xyz", state[6:9])
    # State position is COM displacement. Rotate about the source COM while
    # preserving the original level-pose mesh clearance used by this viewer.
    com = airframe["flight_center_of_mass"]
    data.qpos[:3] = state[:3] + model.qpos0[:3] + com - attitude.apply(com)
    quaternion_xyzw = attitude.as_quat()
    data.qpos[3:7] = quaternion_xyzw[[3, 0, 1, 2]]
    data.qvel[:3] = state[3:6] - attitude.apply(np.cross(state[9:12], com))
    data.qvel[3:6] = state[9:12]
    data.time = sim_time
    if propeller_angles is None:
        propeller_angles = (
            PROPELLER_INITIAL_ANGLES + sim_time * state[12:16]
            * PROPELLER_VISUAL_SPEED * PROPELLER_DIRECTIONS
        )
    for i, angle in enumerate(propeller_angles):
        body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"propeller{i + 1}")
        mocap_id = model.body_mocapid[body_id]
        data.mocap_pos[mocap_id] = data.qpos[:3] + attitude.apply(model.body_pos[body_id])
        rotor_rotation = attitude * Rotation.from_rotvec([0.0, 0.0, angle])
        data.mocap_quat[mocap_id] = rotor_rotation.as_quat()[[3, 0, 1, 2]]
        blur_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"propeller_blur{i + 1}")
        model.geom_rgba[blur_id, 3] = 0.06 * np.clip(state[12 + i] / 600.0, 0.0, 1.0)
    mujoco.mj_forward(model, data)


def status_text(playback, state, actual_rt, *, control="Altitude PID",
                command="Takeoff + hover", target_height=1.0):
    """Drone Lab's native two-column telemetry layout."""
    labels = (
        "Env\nStep\nStatus\nSim time\nSpeed\nTarget RT\nActual RT\n"
        "Control\nCommand\nHeight\nTarget height\nVertical speed\nThrust\nRotor speed"
    )
    values = "\n".join((
        "1/1",
        str(int(round(playback.time_s * FRAME_RATE))),
        playback.status,
        f"{playback.time_s:.2f} / {playback.duration:g} s",
        f"{playback.speed:g}x",
        f"{playback.speed:.2f}x",
        f"{actual_rt:.2f}x",
        control,
        command,
        f"{state[2]:.3f} m",
        f"{target_height:.3f} m" if target_height is not None else "Varies by phase",
        f"{state[5]:+.3f} m/s",
        f"{kf * np.sum(state[12:16] ** 2):.2f} N",
        f"{np.mean(state[12:16]) * 60 / (2 * np.pi):.0f} RPM",
    ))
    return [
        (mujoco.mjtFontScale.mjFONTSCALE_150.value,
         mujoco.mjtGridPos.mjGRID_TOPLEFT.value, labels, values),
        (mujoco.mjtFontScale.mjFONTSCALE_150.value,
         mujoco.mjtGridPos.mjGRID_TOPRIGHT.value,
         "AE 352\nSkydio X2", ""),
        (mujoco.mjtFontScale.mjFONTSCALE_100.value,
         mujoco.mjtGridPos.mjGRID_BOTTOMLEFT.value,
         "SPACE  Pause / resume\nR  Replay    C  Reset camera\n[ / ]  Playback speed", ""),
    ]


def save_snapshot(model, data, output_path):
    """Render the scene without opening an interactive window."""
    from PIL import Image

    output_path = Path(output_path).resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    camera = mujoco.MjvCamera()
    reset_camera(camera, data.qpos[:3])
    with mujoco.Renderer(model, height=900, width=1440) as renderer:
        renderer.update_scene(data, camera=camera, scene_option=display_options())
        Image.fromarray(renderer.render()).save(output_path)
    print(f"Saved scene preview: {output_path}")


def run_viewer(model, data, solution, speed=1.0, show_ui=False, *,
               control="Altitude PID", command="Takeoff + hover", target_height=1.0):
    playback = Playback(duration=float(solution.t[-1]), speed=speed)
    keys = SimpleQueue()
    propellers = PropellerAnimation()

    with mujoco.viewer.launch_passive(
        model, data,
        key_callback=keys.put,
        show_left_ui=show_ui,
        show_right_ui=show_ui,
    ) as viewer:
        # Let MuJoCo finish its initial model load before setting our camera;
        # otherwise the first sync can overwrite it with the default top view.
        viewer.sync()
        with viewer.lock():
            reset_camera(viewer.cam, data.qpos[:3])
            viewer.opt.geomgroup[:] = display_options().geomgroup
            viewer.opt.sitegroup[:] = 0

        previous_time = time.perf_counter()
        sample_wall = previous_time
        sample_sim = 0.0
        actual_rt = 0.0

        while viewer.is_running():
            frame_start = time.perf_counter()
            elapsed = frame_start - previous_time
            playback.advance(elapsed)
            previous_time = frame_start
            reset_view = False
            reset_propellers = False

            # Viewer callbacks run on another thread; process commands here.
            while True:
                try:
                    key = keys.get_nowait()
                except Empty:
                    break
                if key == ord(" "):
                    if playback.status == "FINISHED":
                        playback.restart()
                        reset_propellers = True
                    else:
                        playback.paused = not playback.paused
                elif key == ord("R"):
                    playback.restart()
                    reset_propellers = True
                elif key == ord("C"):
                    reset_view = True
                elif key == ord("["):
                    playback.change_speed(-1)
                elif key == ord("]"):
                    playback.change_speed(1)
                else:
                    continue
                sample_wall, sample_sim = frame_start, playback.time_s
                actual_rt = 0.0

            if frame_start - sample_wall >= 0.4:
                actual_rt = (playback.time_s - sample_sim) / (frame_start - sample_wall)
                sample_wall, sample_sim = frame_start, playback.time_s
            if playback.status != "RUNNING":
                actual_rt = 0.0

            state = solution.sol(playback.time_s)
            if reset_propellers:
                propellers.reset()
            elif not playback.paused:
                # Hold the final pose and animate its recorded motor speeds.
                propellers.advance(elapsed * playback.speed, state[12:16])
            with viewer.lock():
                apply_state(model, data, state, playback.time_s, propellers.angles)
                if reset_view:
                    reset_camera(viewer.cam, data.qpos[:3])
                # Follow position while preserving the user's orbit/zoom.
                viewer.cam.lookat[:] = data.qpos[:3]

            viewer.set_texts(status_text(
                playback, state, actual_rt,
                control=control, command=command, target_height=target_height,
            ))
            viewer.sync()
            remaining = 1.0 / FRAME_RATE - (time.perf_counter() - frame_start)
            if remaining > 0:
                time.sleep(remaining)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=12.0, help="Flight duration in seconds")
    parser.add_argument("--speed", type=float, choices=PLAYBACK_SPEEDS, default=1.0)
    parser.add_argument("--show-ui", action="store_true", help="Show MuJoCo's advanced side panels")
    parser.add_argument("--snapshot", type=Path, help="Save a scene PNG instead of opening the GUI")
    parser.add_argument("--snapshot-time", type=float, default=6.0, help="Simulation time for the PNG")
    args = parser.parse_args(argv)
    if not np.isfinite(args.duration) or args.duration <= 0:
        parser.error("--duration must be positive and finite")
    if args.snapshot and (
        not np.isfinite(args.snapshot_time) or not 0 <= args.snapshot_time <= args.duration
    ):
        parser.error("--snapshot-time must be between zero and --duration")

    solution = simulate_takeoff(args.duration)
    model, data = load_scene()
    if args.snapshot:
        apply_state(model, data, solution.sol(args.snapshot_time), args.snapshot_time)
        save_snapshot(model, data, args.snapshot)
    else:
        apply_state(model, data, solution.sol(0.0), 0.0)
        run_viewer(model, data, solution, args.speed, args.show_ui)


if __name__ == "__main__":
    main()
