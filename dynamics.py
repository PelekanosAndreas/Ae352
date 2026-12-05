
import numpy as np

from translational import translational_acceleration
from rotational import rotational_acceleration
from motor import motor_acceleration, limit_motor_torques
from parameters import mass, gravity, kf, kq
from model_config import DEFAULT_MODEL


def state_derivative(t, state, motor_torques, *, model=DEFAULT_MODEL, motors_enabled=True):
    """16-state 6-DOF flight ODE; SI units, +Z up, intrinsic body rates.

    State = [world position(3), world velocity(3), roll/pitch/yaw(3),
             body p/q/r(3), four nonnegative relative rotor speeds].
    Aerodynamic drag on the airframe and ground contact are not modeled.
    Euler coordinates are used only away from pitch +/-90 degrees.
    """

    velocity = state[3:6]

    phi, theta, psi = state[6:9]

    angular_velocity = state[9:12]

    rotor_speeds = state[12:16]
    motor_torques = (
        limit_motor_torques(rotor_speeds, motor_torques, model=model)
        if motors_enabled else np.zeros(4)
    )

    linear_acceleration = translational_acceleration(
        rotor_speeds, phi, theta, psi, model=model
    )

    angular_acceleration = rotational_acceleration(
        rotor_speeds, angular_velocity, motor_torques, model=model
    )

    rotor_acceleration = motor_acceleration(
        rotor_speeds, motor_torques, angular_acceleration[2], model=model
    )

    p, q, r = angular_velocity

    euler_rates = np.array([
        p + np.sin(phi) * np.tan(theta) * q
          + np.cos(phi) * np.tan(theta) * r,

        np.cos(phi) * q - np.sin(phi) * r,

        (np.sin(phi) * q + np.cos(phi) * r)
        / np.cos(theta)
    ])

    return np.concatenate([
        velocity,
        linear_acceleration,
        euler_rates,
        angular_acceleration,
        rotor_acceleration
    ])


if __name__ == "__main__":

    hover_omega = np.sqrt(mass * gravity / (4 * kf))

    state = np.zeros(16)
    state[12:16] = hover_omega

    motor_torques = np.full(
        4, kq * hover_omega**2
    )

    derivatives = state_derivative(
        0, state, motor_torques
    )

    print("State derivatives:")
    print(np.round(derivatives, 6))
