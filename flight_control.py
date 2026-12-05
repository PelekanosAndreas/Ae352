"""Integral altitude feedback and flight integration with unilateral ground support.

Controller memory is integrated alongside, but separately from, the 16 physical
states. No controller reads the perturbed plant parameters. Ground contact is
a frictionless normal constraint at the reference height, not landing-gear or
rigid-body collision geometry. Touchdown is inelastic; its incoming speed is
retained for verification instead of being hidden by velocity projection.
"""

from dataclasses import dataclass

import numpy as np
from scipy.integrate import solve_ivp

from dynamics import state_derivative
from model_config import DEFAULT_MODEL
from parameters import gravity

ALTITUDE_KP = 12.0
ALTITUDE_KD = 6.0
ALTITUDE_KI = 8.0
ACCELERATION_LIMIT = 3.0
BIAS_LIMIT = 0.4 * gravity
INTEGRATION_SPEED_WINDOW = 0.2  # m/s of vertical reference velocity.
LIFTOFF_ACCELERATION = 1e-4  # Numerical hysteresis, m/s^2.


def altitude_command(height, vertical_speed, reference, bias=0.0):
    """Return desired vertical acceleration and learned thrust multiplier.

    The integrator learns a correction to nominal hover thrust. Apply its
    multiplier to the whole requested force vector, preserving thrust direction
    and horizontal feedforward under a constant thrust/mass calibration error.
    """
    target_height, target_speed, target_acceleration = reference
    raw = target_acceleration + ALTITUDE_KP*(target_height-height) + ALTITUDE_KD*(target_speed-vertical_speed)
    acceleration = np.clip(raw, -ACCELERATION_LIMIT, ACCELERATION_LIMIT)
    scale = 1.0 + np.clip(bias, -BIAS_LIMIT, BIAS_LIMIT)/gravity
    return float(acceleration), float(scale)


def altitude_bias_rate(height, vertical_speed, reference, bias):
    """Conditional integration prevents windup at acceleration/bias limits."""
    target_height, target_speed, target_acceleration = reference
    # Learn steady thrust errors rather than accumulating the large initial
    # height step during a fast climb. Smooth trajectory tracking still adapts.
    if abs(target_speed-vertical_speed) > INTEGRATION_SPEED_WINDOW:
        return 0.0
    error = target_height-height
    rate = ALTITUDE_KI*error
    raw = target_acceleration + ALTITUDE_KP*error + ALTITUDE_KD*(target_speed-vertical_speed)
    if (raw >= ACCELERATION_LIMIT and rate > 0) or (raw <= -ACCELERATION_LIMIT and rate < 0):
        return 0.0
    if (bias >= BIAS_LIMIT and rate > 0) or (bias <= -BIAS_LIMIT and rate < 0):
        return 0.0
    return float(rate)


@dataclass
class FlightSolution:
    t: np.ndarray
    y: np.ndarray
    altitude_bias: np.ndarray
    torque_requests: np.ndarray
    contacts: list
    nfev: int
    _extended_solution: object
    landing_time: float | None = None
    success: bool = True
    message: str = "Flight integrated successfully."

    def sol(self, time_s):
        return self._extended_solution(time_s)[:16]

    @property
    def motors_enabled(self):
        return np.ones_like(self.t, dtype=bool) if self.landing_time is None else self.t < self.landing_time


def torque_history(solution, controller):
    """Use the requests from the actual controller-memory history for energy."""
    if hasattr(solution, "torque_requests"):
        return solution.torque_requests
    return np.array([controller(t, state) for t, state in zip(solution.t, solution.y.T)])


def simulate_flight(controller, reference, initial_state, times, *,
                    model=DEFAULT_MODEL, rtol=1e-6, atol=1e-8,
                    max_step=np.inf, ground_height=0.0, disarm_after=None):
    """Integrate physical state plus one altitude-feedback state.

    The controller's nominal coefficients are fixed when model is perturbed.
    Output y remains (16,N), and sol(t) returns only physical states.
    """
    times = np.asarray(times, dtype=float)
    initial_state = np.asarray(initial_state, dtype=float)
    if times.ndim != 1 or len(times) < 2 or not np.all(np.isfinite(times)) or np.any(np.diff(times) <= 0):
        raise ValueError("Flight times must be finite and strictly increasing.")
    if initial_state.shape != (16,) or not np.all(np.isfinite(initial_state)):
        raise ValueError("Initial physical state must contain 16 finite values.")
    if not np.isfinite(ground_height) or initial_state[2] < ground_height-1e-10:
        raise ValueError("Initial position must be on or above the reference ground.")
    current = np.r_[initial_state.copy(), 0.0]
    current_time, end_time = float(times[0]), float(times[-1])
    contacts, segments = [], []
    landing_time = None
    nfev = 0

    def free_derivative(t, extended):
        state, bias = extended[:16], extended[16]
        if landing_time is not None and t >= landing_time:
            physical = state_derivative(t, state, np.zeros(4), model=model, motors_enabled=False)
            return np.r_[physical, 0.0]
        torque = controller(t, state, bias)
        physical = state_derivative(t, state, torque, model=model)
        memory = altitude_bias_rate(state[2], state[5], reference(t), bias)
        return np.r_[physical, memory]

    grounded = current[2] <= ground_height+1e-12 and current[5] <= 0
    if grounded:
        current[2], current[5] = ground_height, 0.0
        grounded = free_derivative(current_time, current)[5] <= LIFTOFF_ACCELERATION

    for _ in range(100):
        if current_time >= end_time:
            break
        if grounded and landing_time is None and free_derivative(current_time,current)[5] > LIFTOFF_ACCELERATION:
            grounded = False
        contact_mode = grounded

        def derivative(t, extended):
            result = free_derivative(t, extended)
            if contact_mode:
                result[2], result[5] = 0.0, 0.0
            return result

        if grounded:
            def event(t, extended):
                return -1.0 if landing_time is not None else free_derivative(t, extended)[5]-LIFTOFF_ACCELERATION
            event.direction = 1
        else:
            def event(t, extended):
                return extended[2]-ground_height
            event.direction = -1
        event.terminal = True
        segment = solve_ivp(
            derivative, (current_time, end_time), current,
            rtol=rtol, atol=atol, max_step=max_step,
            dense_output=True, events=event,
        )
        if not segment.success:
            raise RuntimeError(segment.message)
        nfev += segment.nfev
        segments.append((current_time, float(segment.t[-1]), segment.sol))
        next_time = float(segment.t[-1])
        current = segment.y[:, -1].copy()
        if not len(segment.t_events[0]):
            current_time = end_time
            break
        if not grounded:
            incoming_speed = float(current[5])
            contacts.append({
                "time_s": next_time,
                "vertical_speed_before_m_s": incoming_speed,
                "normal_impulse_n_s": max(0.0, -model.mass*incoming_speed),
            })
        if not grounded and disarm_after is not None and next_time >= disarm_after:
            landing_time = next_time
        current[2], current[5] = ground_height, 0.0
        grounded = not grounded
        current_time = next_time
    else:
        raise RuntimeError("Too many ground transitions; check contact/controller settings.")

    def extended_solution(t):
        query = np.asarray(t, dtype=float)
        flat = np.atleast_1d(query).ravel()
        if not np.all(np.isfinite(flat)) or np.any(flat < times[0]) or np.any(flat > times[-1]):
            raise ValueError("Requested playback time is outside the integrated flight.")
        result = np.empty((17, len(flat)))
        for start, end, dense in segments:
            mask = (flat >= start) & (flat <= end)
            if np.any(mask):
                result[:, mask] = dense(flat[mask])
        for contact in contacts:
            exact = flat == contact["time_s"]
            result[2,exact], result[5,exact] = ground_height, 0.0
        return result[:, 0] if query.ndim == 0 else result.reshape((17,)+query.shape)

    extended = extended_solution(times)
    # Project the final event too if the integration ends exactly at touchdown.
    for contact in contacts:
        exact = times == contact["time_s"]
        extended[2, exact], extended[5, exact] = ground_height, 0.0
    states, bias = extended[:16], extended[16]
    enabled = np.ones_like(times, dtype=bool) if landing_time is None else times < landing_time
    requests = np.zeros((len(times), 4))
    for i in np.flatnonzero(enabled):
        requests[i] = controller(times[i], states[:, i], bias[i])
    return FlightSolution(times, states, bias, requests, contacts, nfev, extended_solution,
                          landing_time=landing_time)
