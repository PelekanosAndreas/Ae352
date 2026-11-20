"""Read physical airframe parameters from DeepMind's original X2 MJCF.

Source: https://github.com/google-deepmind/mujoco_menagerie/tree/main/skydio_x2
The upstream model supplies rigid-body properties and thrust/torque actuators.
It does not supply motor electrical, propeller RPM, rotor-response, or battery
parameters. Those are explicit extensions in parameters.py, not X2 facts.
"""

from hashlib import sha256
from pathlib import Path

import mujoco
import numpy as np

SOURCE_PATH=Path(__file__).resolve().parent/"skydio_x2"/"x2.xml"
# The original mesh nose is -X. Our viewer and controller use +X forward.
SOURCE_TO_FLIGHT=np.diag([-1.0,-1.0,1.0])


def load_airframe(path=SOURCE_PATH):
    path=Path(path)
    model=mujoco.MjModel.from_xml_path(str(path))
    body=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_BODY,"x2")
    if body<0: raise ValueError("The MJCF must contain the x2 body.")
    rotation=np.empty(9)
    mujoco.mju_quat2Mat(rotation,model.body_iquat[body])
    rotation=rotation.reshape(3,3)
    source_inertia=rotation@np.diag(model.body_inertia[body])@rotation.T
    inertia=SOURCE_TO_FLIGHT@source_inertia@SOURCE_TO_FLIGHT.T
    source_com=model.body_ipos[body].copy()
    records=[]
    for i in range(1,5):
        site=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_SITE,f"thrust{i}")
        actuator=mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_ACTUATOR,f"thrust{i}")
        if site<0 or actuator<0: raise ValueError("Four named thrust sites and actuators are required.")
        position=SOURCE_TO_FLIGHT@(model.site_pos[site]-source_com)
        gear=model.actuator_gear[actuator]
        if not np.allclose(gear[:3],[0,0,1]) or not np.allclose(gear[3:5],0):
            raise ValueError("Expected +Z thrust with an axial reaction torque.")
        records.append({"source_motor":i,"position":position,
                        "yaw_per_thrust":float(gear[5]),
                        "thrust_limit":float(model.actuator_ctrlrange[actuator,1])})
    ordered=[]
    for sx,sy in [(1,1),(-1,1),(-1,-1),(1,-1)]:
        matches=[record for record in records if np.sign(record['position'][0])==sx and np.sign(record['position'][1])==sy]
        if len(matches)!=1: raise ValueError("Thrust sites must occupy the four rotor quadrants.")
        ordered.append(matches[0])
    yaw=np.array([record['yaw_per_thrust'] for record in ordered])
    if not np.allclose(np.abs(yaw),np.abs(yaw[0])):
        raise ValueError("This model requires equal drag/thrust ratio magnitudes.")
    return {
        "source":str(path),"source_sha256":sha256(path.read_bytes()).hexdigest(),
        "mass":float(model.body_mass[body]),"inertia":inertia,
        "source_center_of_mass":source_com,
        "flight_center_of_mass":SOURCE_TO_FLIGHT@source_com,
        "rotor_positions":np.array([record['position'] for record in ordered]),
        "source_motor_order":[record['source_motor'] for record in ordered],
        "yaw_reaction_signs":np.sign(yaw),"drag_to_thrust":float(abs(yaw[0])),
        "rotor_thrust_limit":min(record['thrust_limit'] for record in ordered),
    }
