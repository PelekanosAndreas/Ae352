"""Shared battery accounting for the same applied shaft torques as the ODE."""

import numpy as np
from scipy.integrate import cumulative_trapezoid

from motor import motor_operating_point
from model_config import DEFAULT_MODEL


def power_history(states, requested_torques, *, model=DEFAULT_MODEL, motors_enabled=None):
    """states: (16,N); torque requests: (N,4). No regeneration is credited.

    Vmotor = Kt*Omega + R*I; I = tau_shaft/Kt + I0.
    Pbattery = sum(Vmotor*I)/eta_ESC + Pelectronics.
    Winding current is distinct from battery current under PWM.
    """
    speeds = np.maximum(np.asarray(states)[12:16].T, 0.0)
    torques, currents, voltages = motor_operating_point(speeds, requested_torques, model=model)
    if motors_enabled is not None:
        enabled = np.asarray(motors_enabled, dtype=bool)
        if enabled.shape != speeds.shape[:-1]:
            raise ValueError("Expected one motor-enable flag per state sample.")
        enabled = enabled[:, None]
        torques = np.where(enabled, torques, 0.0)
        currents = np.where(enabled, currents, 0.0)
        voltages = np.where(enabled, voltages, model.motor_torque_constant * speeds)
    motor_electrical = np.sum(voltages * currents, axis=-1)
    battery_power = motor_electrical / model.esc_efficiency + model.electronics_power
    return {
        "applied_torques": torques,
        "winding_currents": currents,
        "terminal_voltages": voltages,
        "shaft_power": np.sum(torques * speeds, axis=-1),
        "motor_electrical_power": motor_electrical,
        "battery_power": battery_power,
        "battery_current": battery_power / model.battery_voltage,
    }


def energy_history(times, states, requested_torques, *, model=DEFAULT_MODEL, motors_enabled=None):
    times = np.asarray(times, dtype=float)
    states = np.asarray(states, dtype=float)
    requested_torques = np.asarray(requested_torques, dtype=float)
    if times.ndim != 1 or len(times) < 2:
        raise ValueError("Energy history requires at least two time samples.")
    if not np.all(np.isfinite(times)) or np.any(np.diff(times) <= 0):
        raise ValueError("Energy history times must be finite and strictly increasing.")
    if states.shape != (16, len(times)) or requested_torques.shape != (len(times), 4):
        raise ValueError("Expected states (16, N) and torque requests (N, 4).")
    if not np.all(np.isfinite(states)) or not np.all(np.isfinite(requested_torques)):
        raise ValueError("Energy history states and torques must be finite.")
    result = power_history(states, requested_torques, model=model, motors_enabled=motors_enabled)
    used = cumulative_trapezoid(result["battery_power"], times, initial=0.0) / 3600.0
    result.update({
        "energy_used_wh": used,
        "nominal_remaining_wh": model.battery_energy - used,
        "usable_remaining_wh": model.battery_usable_energy - used,
    })
    return result
