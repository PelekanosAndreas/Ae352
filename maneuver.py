
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp, trapezoid

from parameters import (
    mass, gravity, kf, kq, rotor_inertia,
    rotor_positions, inertia, battery_energy,
    motor_torque_constant, motor_resistance
)
from dynamics import state_derivative
from motor import limit_motor_torques
from energy import energy_history
from parameters import rotor_thrust_limit, yaw_reaction_signs
from model_config import DEFAULT_MODEL
from flight_control import altitude_command, simulate_flight, torque_history


folder = Path(__file__).resolve().parent

spin_directions = yaw_reaction_signs

mixing_matrix = np.vstack([
    np.ones(4),
    rotor_positions[:, 1],
    -rotor_positions[:, 0],
    spin_directions * kq / kf
])


def move(t, start, end, initial, final):
    if t <= start:
        return initial, 0.0, 0.0
    if t >= end:
        return final, 0.0, 0.0

    duration = end - start
    s = (t - start) / duration

    position = 10 * s**3 - 15 * s**4 + 6 * s**5
    velocity = (30 * s**2 - 60 * s**3 + 30 * s**4) / duration
    acceleration = (60 * s - 180 * s**2 + 120 * s**3) / duration**2

    return (
        initial + (final - initial) * position,
        (final - initial) * velocity,
        (final - initial) * acceleration
    )


def desired_state(t):
    x, vx, ax = move(t, 9, 14, 0, 5)
    y, vy, ay = move(t, 24, 29, 0, 5)
    z, vz, az = move(t, 0, 6, 0, 1)

    if t >= 32:
        z, vz, az = move(t, 32, 252, 1, -0.02)  # reference crosses ground; contact stops physical descent

    yaw, yaw_rate, yaw_acc = move(
        t, 17, 21, 0, np.pi / 2
    )

    position = np.array([x, y, z])
    velocity = np.array([vx, vy, vz])
    acceleration = np.array([ax, ay, az])

    return position, velocity, acceleration, yaw, yaw_rate, yaw_acc


def maneuver_controller(t, state, altitude_bias=0.0):
    position = state[0:3]
    velocity = state[3:6]

    phi, theta, psi = state[6:9]

    angular_velocity = state[9:12]
    rotor_speeds = np.maximum(state[12:16], 0.0)

    target_pos, target_vel, target_acc, yaw, yaw_rate, yaw_acc = desired_state(t)

    acceleration = (
        target_acc
        + np.array([4.0, 4.0, 4.0]) * (target_pos - position)
        + np.array([4.0, 4.0, 4.0]) * (target_vel - velocity)
    )

    acceleration = np.clip(acceleration, -3.0, 3.0)
    acceleration[2], thrust_scale = altitude_command(
        state[2], state[5], (target_pos[2], target_vel[2], target_acc[2]), altitude_bias,
    )

    force = acceleration + np.array([
        0.0, 0.0, gravity
    ])

    magnitude = np.linalg.norm(force)

    force_yaw = np.array([
        np.cos(yaw) * force[0] + np.sin(yaw) * force[1],
        -np.sin(yaw) * force[0] + np.cos(yaw) * force[1],
        force[2]
    ])

    desired_roll = np.arcsin(
        np.clip(-force_yaw[1] / magnitude, -0.5, 0.5)
    )

    desired_pitch = np.arctan2(
        force_yaw[0], force_yaw[2]
    )

    angle_error = np.array([
        desired_roll - phi,
        desired_pitch - theta,
        (yaw - psi + np.pi) % (2 * np.pi) - np.pi
    ])

    angular_acceleration = (
        # Faster roll/pitch settling removes residual drift at hover checkpoints.
        # Reference positions, phase times, and yaw gains remain unchanged.
        np.array([80.0, 80.0, 12.0]) * angle_error
        - np.array([16.0, 16.0, 6.0]) * angular_velocity
        + np.array([0.0, 0.0, 6.0 * yaw_rate + yaw_acc])
    )

    body_torque = (
        inertia @ angular_acceleration
        + np.cross(
            angular_velocity,
            inertia @ angular_velocity
        )
    )

    body_torque[:2] = np.clip(
        body_torque[:2], -0.15, 0.15
    )

    body_torque[2] = np.clip(
        body_torque[2], -0.04, 0.04
    )

    thrust = thrust_scale * mass * magnitude

    rotor_thrusts = np.linalg.solve(
        mixing_matrix,
        np.r_[thrust, body_torque]
    )

    rotor_thrusts = np.clip(
        rotor_thrusts, 0.01, rotor_thrust_limit
    )

    target_speeds = np.sqrt(rotor_thrusts / kf)

    motor_torques = (
        kq * rotor_speeds**2
        + rotor_inertia * 35.0
        * (target_speeds - rotor_speeds)
    )

    return limit_motor_torques(rotor_speeds, motor_torques)


def controlled_dynamics(t, state):
    """Zero-memory physical RHS; simulate() integrates the feedback memory."""
    return state_derivative(
        t, state, maneuver_controller(t, state)
    )


def simulate(rtol=1e-6, atol=1e-8, max_step=0.06, *, model=DEFAULT_MODEL, duration=252.0):
    initial_state = np.zeros(16)

    initial_state[12:16] = np.sqrt(
        mass * gravity / (4 * kf)
    )

    if not np.isfinite(duration) or duration <= 0:
        raise ValueError("Duration must be positive and finite.")
    simulation_time = np.linspace(0, duration, int(np.ceil(duration*10))+1)
    def altitude_reference(t):
        position, velocity, acceleration, *_ = desired_state(t)
        return position[2], velocity[2], acceleration[2]
    return simulate_flight(
        maneuver_controller, altitude_reference, initial_state, simulation_time,
        model=model, rtol=rtol, atol=atol, max_step=max_step, disarm_after=32.0,
    )


def main(show=True):
    solution = simulate()
    trajectory_path = folder / "maneuver_trajectory.npz"

    np.savez(
        trajectory_path,
        model_id="f450-symmetric-v1",
        time=solution.t,
        state=solution.y,
        altitude_bias=solution.altitude_bias,
        torque_requests=solution.torque_requests,
        motors_enabled=solution.motors_enabled,
    )

    print("Trajectory saved:", trajectory_path)
    print("Touchdown events:", solution.contacts)


    x, y, z = solution.y[0:3]
    vx, vy, vz = solution.y[3:6]

    yaw = np.degrees(solution.y[8])

    first_leg = np.interp([9, 14], solution.t, x)
    second_leg = np.interp([24, 29], solution.t, y)

    landing_mask = solution.t >= 32

    motor_torques = torque_history(solution, maneuver_controller)

    rotor_speeds = solution.y[12:16].T

    electrical = energy_history(solution.t, solution.y, motor_torques,
                                motors_enabled=solution.motors_enabled)
    currents = electrical["winding_currents"]
    power = electrical["battery_power"]
    energy_used = float(electrical["energy_used_wh"][-1])

    print("Final position:", np.round(solution.y[0:3, -1], 4))

    print(
        "First leg mean speed:",
        round((first_leg[1] - first_leg[0]) / 5, 4),
        "m/s"
    )

    print(
        "Second leg mean speed:",
        round((second_leg[1] - second_leg[0]) / 5, 4),
        "m/s"
    )

    print(
        "Yaw after turn:",
        round(np.interp(24, solution.t, yaw), 4),
        "degrees"
    )

    print(
        "Maximum descent speed:",
        round(np.max(np.abs(vz[landing_mask])), 6),
        "m/s"
    )

    print(
        "Vertical speed at final time:",
        round(vz[-1], 6),
        "m/s"
    )

    print(
        "Energy used:",
        round(energy_used, 3),
        "Wh"
    )

    print(
        "Battery remaining:",
        round(battery_energy - energy_used, 3),
        "Wh"
    )


    rotor_rpm = rotor_speeds * 60 / (2 * np.pi)

    rotor_thrusts = kf * rotor_speeds**2

    max_current = np.max(currents)
    max_motor_torque = np.max(np.abs(electrical["applied_torques"]))
    max_rotor_speed = np.max(rotor_rpm)
    max_rotor_thrust = np.max(rotor_thrusts)

    print("Maximum motor current:", round(max_current, 3), "A")
    print("Maximum motor torque:", round(max_motor_torque, 5), "N m")
    print("Maximum rotor speed:", round(max_rotor_speed, 2), "RPM")
    print("Maximum rotor thrust:", round(max_rotor_thrust, 3), "N")

    print("Thrust limit satisfied:", max_rotor_thrust <= rotor_thrust_limit)
    print("Battery capacity satisfied:", energy_used < DEFAULT_MODEL.battery_usable_energy)


    fig, ax = plt.subplots(figsize=(8, 7))

    ax.plot(x, y, label="Actual path")

    ax.plot(
        [0, 5, 5],
        [0, 0, 5],
        "r--",
        label="Target path"
    )

    ax.scatter(
        [0, 5, 5],
        [0, 0, 5]
    )

    ax.set_xlabel("X position (m)")
    ax.set_ylabel("Y position (m)")
    ax.set_aspect("equal")
    ax.grid(True)
    ax.legend()

    plt.tight_layout()
    plt.savefig(folder / "maneuver_path.png", dpi=300)


    fig, axes = plt.subplots(
        3, 1, figsize=(10, 8), sharex=True
    )

    axes[0].plot(solution.t, z)
    axes[0].set_ylabel("Altitude (m)")

    axes[1].plot(solution.t, yaw)
    axes[1].set_ylabel("Yaw (degrees)")

    axes[2].plot(solution.t, vz)
    axes[2].set_ylabel("Vertical speed (m/s)")
    axes[2].set_xlabel("Time (s)")

    for axis in axes:
        axis.grid(True)

    plt.tight_layout()
    plt.savefig(folder / "maneuver_performance.png", dpi=300)

    if show:
        plt.show()
    else:
        plt.close("all")
    return solution


if __name__ == "__main__":
    main()
