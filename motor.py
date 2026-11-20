
import numpy as np
from model_config import DEFAULT_MODEL

from parameters import (
    mass, gravity, kf, kq, yaw_reaction_signs,
)


def limit_motor_torques(rotor_speeds, requested_torques, voltage=None, *, model=DEFAULT_MODEL):
    """Nonregenerative DC-equivalent drive, with current and back-EMF limits.

    Commands are net shaft torques; current also supplies the approximate
    no-load loss. Constant bus voltage and instantaneous current control are
    assumptions. This is not a detailed BLDC/ESC switching model.
    """
    return motor_operating_point(rotor_speeds, requested_torques, voltage, model=model)[0]


def motor_operating_point(rotor_speeds, requested_torques, voltage=None, *, model=DEFAULT_MODEL):
    """Return actual shaft torque, equivalent winding current, terminal voltage.

    If back EMF prevents the drive from supplying its no-load loss current,
    net shaft torque becomes negative as the rotor coasts down. At overspeed
    the current is zero; open-circuit back EMF may exceed the bus voltage.
    No regenerative energy is credited.
    """
    speeds = np.maximum(np.asarray(rotor_speeds, dtype=float), 0.0)
    voltage = model.battery_voltage if voltage is None else voltage
    requested = np.clip(requested_torques, 0.0, model.motor_torque_limit)
    active = (speeds > 0.0) | (requested > 0.0)
    loss_current = model.motor_no_load_current * active
    available_current = np.clip(
        (voltage - model.motor_torque_constant * speeds) / model.motor_resistance,
        0.0, model.motor_current_limit,
    )
    currents = np.minimum(requested / model.motor_torque_constant + loss_current, available_current)
    torques = np.minimum(requested, model.motor_torque_constant * (currents - loss_current))
    voltages = model.motor_torque_constant * speeds + model.motor_resistance * currents
    return torques, currents, voltages


def motor_acceleration(rotor_speeds, motor_torques, body_yaw_acceleration=0.0, *, model=DEFAULT_MODEL):
    """Relative rotor rates, including acceleration of their supporting frame.

    J*(Omega_dot + d*r_dot) = tau_shaft - kq*Omega*abs(Omega),
    where physical spin d = -yaw_reaction_signs.
    The caller supplies the same limited shaft torque as the body equation.
    """

    rotor_speeds = np.asarray(rotor_speeds, dtype=float)
    motor_torques = np.asarray(motor_torques, dtype=float)

    aerodynamic_torque = model.kq * rotor_speeds * np.abs(rotor_speeds)

    angular_acceleration = (
        motor_torques - aerodynamic_torque
    ) / model.rotor_inertia + yaw_reaction_signs * body_yaw_acceleration

    return angular_acceleration



if __name__ == "__main__":

    hover_omega = np.sqrt(mass * gravity / (4 * kf))

    rotor_speeds = np.full(4, hover_omega)

    hover_motor_torque = kq * hover_omega**2

    motor_torques = np.full(4, hover_motor_torque)

    motor_torques[0] *= 1.10

    acceleration = motor_acceleration(
        rotor_speeds, motor_torques
    )

    print("Motor angular acceleration:", np.round(acceleration, 3))

