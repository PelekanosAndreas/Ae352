"""Validated plant configurations for testing uncertainty with fixed controllers.

Changing a plant configuration does not change the nominal parameters imported
by the controllers. This prevents sensitivity tests from implicitly retuning.
"""

from dataclasses import dataclass, field
import numpy as np
import parameters as p


@dataclass(frozen=True)
class ModelParameters:
    mass: float = p.mass
    gravity: float = p.gravity
    kf: float = p.kf
    kq: float = p.kq
    rotor_inertia: float = p.rotor_inertia
    inertia: np.ndarray = field(default_factory=lambda: p.inertia.copy())
    rotor_positions: np.ndarray = field(default_factory=lambda: p.rotor_positions.copy())
    battery_voltage: float = p.battery_voltage
    battery_capacity: float = p.battery_capacity
    battery_usable_fraction: float = p.battery_usable_fraction
    esc_efficiency: float = p.esc_efficiency
    electronics_power: float = p.electronics_power
    motor_torque_constant: float = p.motor_torque_constant
    motor_resistance: float = p.motor_resistance
    motor_no_load_current: float = p.motor_no_load_current
    motor_current_limit: float = p.motor_current_limit
    motor_torque_limit: float = p.motor_torque_limit
    rotor_thrust_limit: float = p.rotor_thrust_limit
    _effective_inertia: np.ndarray = field(init=False,repr=False,compare=False)

    def __post_init__(self):
        positive = [self.mass,self.gravity,self.kf,self.kq,self.rotor_inertia,
                    self.battery_voltage,self.battery_capacity,self.motor_torque_constant,
                    self.motor_resistance,self.motor_current_limit,self.motor_torque_limit,
                    self.rotor_thrust_limit]
        nonnegative = [self.electronics_power,self.motor_no_load_current]
        if not np.all(np.isfinite(positive)) or np.any(np.array(positive)<=0):
            raise ValueError("Mass, coefficients, motor limits, and battery values must be positive and finite.")
        if not np.all(np.isfinite(nonnegative)) or np.any(np.array(nonnegative)<0):
            raise ValueError("Loss current and electronics power must be nonnegative and finite.")
        if not 0 < self.esc_efficiency <= 1 or not 0 < self.battery_usable_fraction <= 1:
            raise ValueError("Efficiency and usable energy fraction must be in (0, 1].")
        inertia=np.array(self.inertia,dtype=float,copy=True)
        positions=np.array(self.rotor_positions,dtype=float,copy=True)
        if inertia.shape!=(3,3) or not np.all(np.isfinite(inertia)) or not np.allclose(inertia,inertia.T,atol=1e-14,rtol=0):
            raise ValueError("Inertia must be a finite, symmetric 3x3 matrix.")
        moments=np.linalg.eigvalsh(inertia)
        if np.any(moments<=0) or moments[-1]>sum(moments[:2])+1e-12:
            raise ValueError("Principal inertias must be positive and satisfy the triangle inequalities.")
        effective=inertia-np.diag([0,0,4*self.rotor_inertia])
        if np.any(np.linalg.eigvalsh(effective)<=0):
            raise ValueError("Locked inertia must include the four axial rotor inertias.")
        if positions.shape!=(4,3) or not np.all(np.isfinite(positions)):
            raise ValueError("Rotor positions must be a finite (4,3) array.")
        for name,value in [("inertia",inertia),("rotor_positions",positions),("_effective_inertia",effective)]:
            value.setflags(write=False)
            object.__setattr__(self,name,value)

    @property
    def body_effective_inertia(self):
        return self._effective_inertia

    @property
    def battery_energy(self):
        return self.battery_voltage*self.battery_capacity

    @property
    def battery_usable_energy(self):
        return self.battery_energy*self.battery_usable_fraction


DEFAULT_MODEL=ModelParameters()
