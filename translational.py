
import numpy as np

from parameters import mass, gravity, kf
from rotation import rotation_matrix
from model_config import DEFAULT_MODEL


def translational_acceleration(rotor_speeds, phi, theta, psi, *, model=DEFAULT_MODEL):

    rotor_speeds = np.asarray(rotor_speeds)

    total_thrust = model.kf * np.sum(rotor_speeds**2)

    thrust_body = np.array([0, 0, total_thrust])

    R = rotation_matrix(phi, theta, psi)
    thrust_world = R @ thrust_body

    gravity_force = np.array([0, 0, -model.mass * model.gravity])

    acceleration = (thrust_world + gravity_force) / model.mass

    return acceleration


if __name__ == "__main__":

    hover_omega = np.sqrt(mass * gravity / (4 * kf))

    rotor_speeds = np.array([hover_omega] * 4)

    acceleration = translational_acceleration(
        rotor_speeds, 0, 0, 0
    )

    print("Acceleration:", np.round(acceleration, 6))
