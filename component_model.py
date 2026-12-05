"""Traceable motor/propeller estimates for the proposed F450 airframe.

Reference numeric data are in data/components/reference_data.json.
The torque fit is an APC manufacturer prediction, not flight identification.
"""

import json
from pathlib import Path

import numpy as np

REFERENCE_PATH = Path(__file__).resolve().parent / "data/components/reference_data.json"
REFERENCE = json.loads(REFERENCE_PATH.read_text(encoding="utf-8"))


def fit_squared_speed_coefficient(rpm, force_or_torque):
    """Least-squares fit y=k*Omega^2 through zero; rpm converted to rad/s."""
    rpm = np.asarray(rpm, dtype=float)
    x = (rpm * 2*np.pi/60)**2
    y = np.asarray(force_or_torque, dtype=float)
    if x.ndim != 1 or x.shape != y.shape or len(x) < 2:
        raise ValueError("Supply matching one-dimensional arrays with at least two samples.")
    if not np.all(np.isfinite(x)) or not np.all(np.isfinite(y)) or np.any(rpm <= 0) or np.any(y <= 0):
        raise ValueError("Reference speeds and responses must be positive and finite.")
    return float(x @ y / (x @ x))


def calibrated_coefficients():
    bench = np.array(REFERENCE["sunnysky"]["bench_rows"], dtype=float)
    prediction = np.array(REFERENCE["apc_static"]["rows"], dtype=float)
    # Only fit the operating range around hover, not the whole speed range.
    predicted_mask = (prediction[:,0] >= 4000) & (prediction[:,0] <= 8000)
    prediction = prediction[predicted_mask]
    omega = prediction[:,0] * 2*np.pi/60
    return {
        "kf_bench": fit_squared_speed_coefficient(bench[:,0], bench[:,1]*9.81/1000),
        # Shaft power, unlike input battery power, can identify aerodynamic torque.
        "kq_prediction": fit_squared_speed_coefficient(prediction[:,0], prediction[:,1]/omega),
        "kf_prediction": fit_squared_speed_coefficient(prediction[:,0], prediction[:,2]),
    }


def rotor_inertia_bound():
    """Propeller inertia plus an upper bound for the motor's rotating mass.

    Put the ENTIRE published motor mass at the published rotor radius. The
    real rotating bell is only part of that mass and lies within that radius.
    Adapters are excluded and must be supplied if present in a physical build.
    """
    motor = REFERENCE["sunnysky"]
    propeller = REFERENCE["apc_geometry"]
    return propeller["polar_inertia_kg_m2"] + motor["mass_kg"]*(motor["rotor_diameter_m"]/2)**2
