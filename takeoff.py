
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp, trapezoid

from parameters import (
    mass, gravity, kf, kq, rotor_inertia,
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


def takeoff_controller(t, state, altitude_bias=0.0):

    altitude = state[2]
    vertical_velocity = state[5]
    rotor_speeds = state[12:16]

    target_acceleration, thrust_scale = altitude_command(
        altitude, vertical_velocity, (1.0, 0.0, 0.0), altitude_bias,
    )

    total_thrust = np.clip(
        thrust_scale * mass * (gravity + target_acceleration),
        0.0, 4 * rotor_thrust_limit
    )

    target_rotor_speed = np.sqrt(total_thrust / (4 * kf))

    motor_torques = (
        kq * rotor_speeds**2
        + rotor_inertia * 25.0 * (target_rotor_speed - rotor_speeds)
    )

    return limit_motor_torques(rotor_speeds, motor_torques)


def controlled_dynamics(t, state):
    """Zero-memory physical RHS; simulate() integrates the feedback memory."""

    motor_torques = takeoff_controller(t, state)

    return state_derivative(t, state, motor_torques)


hover_omega = np.sqrt(mass * gravity / (4 * kf))

def simulate(rtol=1e-7, atol=1e-9, *, model=DEFAULT_MODEL, duration=132.0, sample_rate=10):
    initial_state = np.zeros(16)
    initial_state[12:16] = hover_omega

    if not np.isfinite(duration) or duration <= 0 or not np.isfinite(sample_rate) or sample_rate <= 0:
        raise ValueError("Duration and sample rate must be positive and finite.")
    time = np.linspace(0, duration, int(np.ceil(duration*sample_rate))+1)
    return simulate_flight(
        takeoff_controller, lambda t: (1.0, 0.0, 0.0), initial_state, time,
        model=model, rtol=rtol, atol=atol,
    )


def main(show=True):
    solution = simulate()
    trajectory_path = folder / "hover_trajectory.npz"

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

    print("Final position:", np.round(solution.y[0:3, -1], 6))
    print("Final velocity:", np.round(solution.y[3:6, -1], 6))
    print("Final orientation:", np.round(solution.y[6:9, -1], 6))
    print("Maximum altitude:", round(np.max(solution.y[2]), 6))


    hover_mask = solution.t >= 12

    hover_altitude = solution.y[2, hover_mask]
    hover_velocity = solution.y[5, hover_mask]

    max_altitude_error = np.max(np.abs(hover_altitude - 1.0))
    max_vertical_speed = np.max(np.abs(hover_velocity))

    print("Maximum altitude error:", max_altitude_error, "m")
    print("Maximum vertical speed:", max_vertical_speed, "m/s")


    motor_torques = torque_history(solution, takeoff_controller)

    rotor_speeds = solution.y[12:16].T

    electrical = energy_history(solution.t, solution.y, motor_torques)
    motor_currents = electrical["winding_currents"]
    total_power = electrical["battery_power"]
    energy_used = float(electrical["energy_used_wh"][-1])

    energy_remaining = battery_energy - energy_used

    battery_used = 100 * energy_used / battery_energy

    print("Battery capacity:", round(battery_energy, 3), "Wh")
    print("Energy consumed:", round(energy_used, 3), "Wh")
    print("Energy remaining:", round(energy_remaining, 3), "Wh")
    print("Battery used:", round(battery_used, 2), "%")


    plt.figure(figsize=(10, 5))

    plt.plot(
        solution.t,
        solution.y[2],
        label="Drone Altitude"
    )

    plt.axhline(
        1.0,
        color="red",
        linestyle="--",
        label="Target Altitude"
    )

    plt.axvline(
        12.0,
        color="gray",
        linestyle=":",
        label="Hover Begins"
    )

    plt.xlabel("Time (s)")
    plt.ylabel("Altitude (m)")
    plt.title("AE 352 - Takeoff and 120 Second Hover")
    plt.legend()
    plt.grid(True)

    plt.savefig(folder / "hover_120s.png", dpi=300)
    if show:
        plt.show()
    else:
        plt.close("all")
    return solution


if __name__ == "__main__":
    main()
