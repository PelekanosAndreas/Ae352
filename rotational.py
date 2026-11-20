
import numpy as np
from model_config import DEFAULT_MODEL

from parameters import rotor_spin_signs, yaw_reaction_signs


def rotational_acceleration(
    rotor_speeds, angular_velocity, motor_torques, *, model=DEFAULT_MODEL
):

    rotor_speeds = np.asarray(rotor_speeds, dtype=float)
    angular_velocity = np.asarray(angular_velocity, dtype=float)
    motor_torques = np.asarray(motor_torques, dtype=float)

    thrusts = model.kf * rotor_speeds**2

    forces = np.zeros((4, 3))
    forces[:, 2] = thrusts

    thrust_torques = np.sum(
        np.cross(model.rotor_positions, forces), axis=0
    )

    # Motor shaft torque reacts on the frame. Do not replace it with drag
    # torque during spin-up or add the same drag reaction a second time.
    yaw_torque = np.sum(yaw_reaction_signs * motor_torques)
    rotor_momentum = np.array([
        0.0, 0.0, model.rotor_inertia * np.dot(rotor_spin_signs, rotor_speeds)
    ])

    total_torque = thrust_torques + np.array([
        0.0, 0.0, yaw_torque
    ])

    angular_acceleration = np.linalg.solve(
        model.body_effective_inertia,
        total_torque - np.cross(
            angular_velocity, model.inertia @ angular_velocity + rotor_momentum
        )
    )

    return angular_acceleration


if __name__ == "__main__":

    from parameters import mass, gravity, kf, kq

    hover_omega = np.sqrt(mass * gravity / (4 * kf))

    rotor_speeds = np.full(4, hover_omega)
    angular_velocity = np.zeros(3)
    motor_torques = np.full(4, kq * hover_omega**2)

    acceleration = rotational_acceleration(
        rotor_speeds, angular_velocity, motor_torques
    )

    print("Angular acceleration:", np.round(acceleration, 6))

