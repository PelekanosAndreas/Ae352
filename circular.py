
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp, trapezoid

from parameters import (
    mass, gravity, kf, kq, rotor_inertia,
    rotor_positions, inertia,
    motor_torque_constant, motor_resistance,
    battery_energy
)
from dynamics import state_derivative
from motor import limit_motor_torques
from energy import energy_history
from parameters import rotor_thrust_limit, yaw_reaction_signs
from model_config import DEFAULT_MODEL
from flight_control import altitude_command, simulate_flight, torque_history


folder = Path(__file__).resolve().parent

radius = 2.0
speed = 0.5
orbit_rate = speed / radius

spin_directions = yaw_reaction_signs

mixing_matrix = np.vstack([
    np.ones(4),
    rotor_positions[:, 1],
    -rotor_positions[:, 0],
    spin_directions * kq / kf
])


def desired_trajectory(t):

    angle = orbit_rate * t

    position = np.array([
        radius * np.cos(angle),
        radius * np.sin(angle),
        1.0
    ])

    velocity = np.array([
        -speed * np.sin(angle),
        speed * np.cos(angle),
        0.0
    ])

    acceleration = np.array([
        -(speed**2 / radius) * np.cos(angle),
        -(speed**2 / radius) * np.sin(angle),
        0.0
    ])

    return position, velocity, acceleration


def circular_controller(t, state, altitude_bias=0.0):

    position = state[0:3]
    velocity = state[3:6]
    angles = state[6:9]
    angular_velocity = state[9:12]
    rotor_speeds = np.maximum(state[12:16], 0.0)

    target_position, target_velocity, target_acceleration = (
        desired_trajectory(t)
    )

    position_error = target_position - position
    velocity_error = target_velocity - velocity

    desired_acceleration = (
        target_acceleration
        + np.array([1.8, 1.8, 4.0]) * position_error
        + np.array([2.8, 2.8, 3.6]) * velocity_error
    )

    desired_acceleration[:2] = np.clip(
        desired_acceleration[:2], -3.0, 3.0
    )

    desired_acceleration[2], thrust_scale = altitude_command(
        state[2], state[5], (target_position[2], target_velocity[2], target_acceleration[2]),
        altitude_bias,
    )

    force_vector = desired_acceleration + np.array([
        0.0, 0.0, gravity
    ])

    force_magnitude = np.linalg.norm(force_vector)

    desired_roll = np.arcsin(
        np.clip(-force_vector[1] / force_magnitude, -0.5, 0.5)
    )

    desired_pitch = np.arctan2(
        force_vector[0], force_vector[2]
    )

    desired_angles = np.array([
        desired_roll, desired_pitch, 0.0
    ])

    angle_error = desired_angles - angles

    desired_angular_acceleration = (
        np.array([18.0, 18.0, 12.0]) * angle_error
        - np.array([8.0, 8.0, 6.0]) * angular_velocity
    )

    desired_torques = (
        inertia @ desired_angular_acceleration
        + np.cross(angular_velocity, inertia @ angular_velocity)
    )

    desired_torques[:2] = np.clip(
        desired_torques[:2], -0.15, 0.15
    )

    desired_torques[2] = np.clip(
        desired_torques[2], -0.04, 0.04
    )

    total_thrust = thrust_scale * mass * force_magnitude

    motor_forces = np.linalg.solve(
        mixing_matrix,
        np.array([total_thrust, *desired_torques])
    )

    motor_forces = np.clip(motor_forces, 0.05, rotor_thrust_limit)

    target_rotor_speeds = np.sqrt(motor_forces / kf)

    motor_torques = (
        kq * rotor_speeds**2
        + rotor_inertia * 35.0
        * (target_rotor_speeds - rotor_speeds)
    )

    return limit_motor_torques(rotor_speeds, motor_torques)


def controlled_dynamics(t, state):
    """Zero-memory physical RHS; simulate() integrates the feedback memory."""

    motor_torques = circular_controller(t, state)

    return state_derivative(t, state, motor_torques)


def simulate(rtol=1e-6, atol=1e-8, max_step=0.015, *, model=DEFAULT_MODEL):
    initial_state = np.zeros(16)

    initial_state[0:3] = [radius, 0.0, 1.0]
    initial_state[3:6] = [0.0, speed, 0.0]
    initial_state[12:16] = np.sqrt(
        mass * gravity / (4 * kf)
    )

    time = np.linspace(0, 80, 1601)

    return simulate_flight(
        circular_controller, lambda t: (1.0, 0.0, 0.0), initial_state, time,
        model=model, rtol=rtol, atol=atol, max_step=max_step,
    )


def main(show=True):
    solution = simulate()
    trajectory_path = folder / "circle_trajectory.npz"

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


    x = solution.y[0]
    y = solution.y[1]
    z = solution.y[2]

    vx = solution.y[3]
    vy = solution.y[4]

    actual_radius = np.sqrt(x**2 + y**2)
    actual_speed = np.sqrt(vx**2 + vy**2)

    test_mask = (
        (solution.t >= 10.0)
        & (solution.t <= 70.0)
    )

    print("Circular flight results")
    print("Minimum radius:", np.min(actual_radius[test_mask]), "m")
    print("Maximum radius:", np.max(actual_radius[test_mask]), "m")
    print("Minimum speed:", np.min(actual_speed[test_mask]), "m/s")
    print("Maximum speed:", np.max(actual_speed[test_mask]), "m/s")
    print("Minimum altitude:", np.min(z[test_mask]), "m")
    print("Maximum altitude:", np.max(z[test_mask]), "m")
    print("Test duration:", 60.0, "s")


    motor_torques = torque_history(solution, circular_controller)

    rotor_speeds = solution.y[12:16].T

    electrical = energy_history(solution.t, solution.y, motor_torques)
    motor_currents = electrical["winding_currents"]
    total_power = electrical["battery_power"]
    energy_used = float(electrical["energy_used_wh"][-1])

    energy_60s = trapezoid(total_power[test_mask], solution.t[test_mask]) / 3600

    energy_remaining = battery_energy - energy_used

    print("Battery capacity:", round(battery_energy, 3), "Wh")
    print("Energy used during 80 seconds:", round(energy_used, 3), "Wh")
    print("Energy used during 60-second test:", round(energy_60s, 3), "Wh")
    print("Energy remaining:", round(energy_remaining, 3), "Wh")
    print("Battery used:", round(100 * energy_used / battery_energy, 2), "%")


    fig, ax = plt.subplots(figsize=(7, 7))

    theta = np.linspace(0, 2 * np.pi, 500)

    ax.plot(
        radius * np.cos(theta),
        radius * np.sin(theta),
        "r--",
        label="Target Circle"
    )

    ax.plot(x, y, label="Drone Trajectory")

    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Y Position (m)")
    ax.set_title("AE 352 - Circular Flight")
    ax.set_aspect("equal")
    ax.legend()
    ax.grid(True)

    plt.savefig(folder / "circular_path.png", dpi=300)


    fig, axes = plt.subplots(2, 1, figsize=(10, 7))

    axes[0].plot(solution.t, z)
    axes[0].axhline(1.0, color="red", linestyle="--")
    axes[0].ticklabel_format(
        axis="y", style="plain", useOffset=False
    )
    axes[0].set_ylabel("Altitude (m)")
    axes[0].grid(True)

    axes[1].plot(solution.t, actual_speed)
    axes[1].axhline(0.5, color="red", linestyle="--")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Horizontal Speed (m/s)")
    axes[1].grid(True)

    plt.tight_layout()
    plt.savefig(folder / "circular_performance.png", dpi=300)

    if show:
        plt.show()
    else:
        plt.close("all")
    return solution


if __name__ == "__main__":
    main()
