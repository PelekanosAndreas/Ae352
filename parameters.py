
import numpy as np
from component_model import REFERENCE, calibrated_coefficients, rotor_inertia_bound
from f450_airframe import load_airframe, BATTERY_VOLTAGE, BATTERY_CAPACITY

# Idealized symmetric F450 configuration; mass and inertia from component estimates.
rotor_inertia = rotor_inertia_bound()
airframe = load_airframe(rotor_inertia)

# Physical properties
mass = airframe["mass"]      # kg, from the component mass budget
gravity = 9.81               # m/s^2

# Rotor geometry (meters)
arm_x = float(np.max(np.abs(airframe["rotor_positions"][:,0])))
arm_y = float(np.max(np.abs(airframe["rotor_positions"][:,1])))

rotor_positions = airframe["rotor_positions"]  # about COM, in +X-forward axes

# Locked-rotor inertia, estimated using the parallel-axis theorem.
inertia = airframe["inertia"]
Ixx, Iyy, Izz = np.diag(inertia)

# SunnySky X2212-III 980KV proposed motor
motor_kv = REFERENCE["sunnysky"]["kv_rpm_per_v"]
motor_torque_constant = 60 / (2 * np.pi * motor_kv)  # SI DC-equivalent N*m/A
motor_resistance = REFERENCE["sunnysky"]["resistance_ohm"]
motor_no_load_current = REFERENCE["sunnysky"]["no_load_current_a_at_10v"]
motor_current_limit = 13.0      # A, conservative DC-equivalent winding-current cap
motor_torque_limit = 0.15       # N*m, net shaft torque command cap
rotor_thrust_limit = airframe["rotor_thrust_limit"]  # highest documented bench thrust, used as allocation/check bound

# APC 9x4.5E proposed propeller
propeller_diameter = 2*REFERENCE["apc_geometry"]["radius_m"]

# Rotor coefficients
_coefficients = calibrated_coefficients()
kf = _coefficients["kf_bench"]           # N*s^2/rad^2; SunnySky thrust/RPM fit
kq = _coefficients["kq_prediction"]    # APC static shaft-power prediction fit
# Positive means positive body yaw reaction. Actual rotor spin is the opposite.
yaw_reaction_signs = airframe["yaw_reaction_signs"]
rotor_spin_signs = -yaw_reaction_signs
# Remove the four locked axial rotor terms when solving the coupled yaw equation.
body_effective_inertia = inertia - np.diag([0.0, 0.0, 4 * rotor_inertia])

# Battery
battery_voltage = BATTERY_VOLTAGE
battery_capacity = BATTERY_CAPACITY
battery_energy = battery_voltage * battery_capacity  # Wh
battery_usable_fraction = REFERENCE["electrical_assumptions"]["usable_energy_fraction"]
battery_usable_energy = battery_energy * battery_usable_fraction
esc_efficiency = REFERENCE["electrical_assumptions"]["esc_efficiency"]
electronics_power = REFERENCE["electrical_assumptions"]["electronics_power_w"]

# Hover calculations
hover_thrust = mass * gravity / 4
hover_omega = np.sqrt(hover_thrust / kf)
hover_rpm = hover_omega * 60 / (2 * np.pi)

if __name__ == "__main__":
    print(f"Hover thrust per rotor: {hover_thrust:.3f} N")
    print(f"Hover motor speed: {hover_rpm:.0f} RPM")
