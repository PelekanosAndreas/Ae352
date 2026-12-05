"""Idealized fourfold-symmetric F450-based mass model, not measured CAD inertia.
Masses from Team 17 PDR Table 4. Positions, splits and equivalent shapes are
explicit engineering estimates; actual packing must be measured to validate.
Coordinates are relative to the central frame plane before shifting to COM.
"""
import numpy as np

WHEELBASE = .450  # DJI F450 diagonal wheelbase
ARM = WHEELBASE / 2
SIGNS = np.array([[1,1],[-1,1],[-1,-1],[1,-1]])
DIRECTIONS = SIGNS / np.sqrt(2)
BATTERY_VOLTAGE = 11.1
BATTERY_CAPACITY = 8.0
PACK_CONTINUOUS_A = 25 * BATTERY_CAPACITY  # proposed 25C pack label
POWER_PATH_CONTINUOUS_A = 30.0  # PM02 V3 supplied connector/wiring rating
POWER_PATH_BURST_A = 60.0  # <60 s, manufacturer rating
BENCH_MAX_THRUST = .785 * 9.81  # highest cited SunnySky bench point, not certified limit


def load_airframe(rotor_inertia):
    parts = []
    def add(name, m, xyz, J):
        parts.append((name, m, np.array(xyz, float), np.array(J, float)))
    def disk(name, m, radius, thickness, z):
        jxy = m * (3*radius**2 + thickness**2)/12
        add(name, m, [0,0,z], np.diag([jxy,jxy,.5*m*radius**2]))
    # Equivalent circular masses enforce ideal rotational symmetry; the actual
    # rectangular battery/boards will depart from this approximation.
    disk('frame center', .082,.065,.012,0)
    disk('battery', .534,.065,.040,-.032)
    disk('flight controller', .0392,.035,.018,.025)
    disk('power module', .020,.027,.012,-.012)
    disk('position sensor', .0152,.025,.014,-.055)
    disk('receiver', .0022,.012,.005,.040)
    disk('wiring/hardware', .030,.060,.018,0)
    for i, d in enumerate(DIRECTIONS):
        def xyz(r,z): return [*(r*d),z]
        # Slender arm from the center to the motor, mass split assumed.
        u = np.r_[d,0.]
        add(f'arm {i+1}', .050,xyz(ARM/2,0),.050*ARM**2/12*(np.eye(3)-np.outer(u,u)))
        # Prop+motor total inertia includes the relative spin inertia once.
        # Transverse approximation treats spinning parts as axisymmetric disks;
        # a 30 mm motor height provides a finite axial extent estimate.
        jxy = rotor_inertia/2 + .057*.030**2/12
        add(f'motor/prop {i+1}',.0753,xyz(ARM,.020),np.diag([jxy,jxy,rotor_inertia]))
        add(f'ESC {i+1}',.0185,xyz(.110,0),np.zeros((3,3)))
        add(f'landing gear {i+1}',.018,xyz(.115,-.075),np.zeros((3,3)))
    mass=sum(p[1] for p in parts)
    com=sum((m*x for _,m,x,_ in parts),np.zeros(3))/mass
    inertia=sum((J+m*((x-com)@(x-com)*np.eye(3)-np.outer(x-com,x-com)) for _,m,x,J in parts),np.zeros((3,3)))
    assert np.allclose(inertia, np.diag([inertia[0,0],inertia[0,0],inertia[2,2]]), atol=1e-12)
    assert np.isclose(mass,1.3698)
    inertia=np.diag([inertia[0,0],inertia[0,0],inertia[2,2]])
    rotor_positions=np.column_stack([ARM*DIRECTIONS,np.full(4,.020)])-com
    return dict(mass=mass,inertia=inertia,rotor_positions=rotor_positions,
                yaw_reaction_signs=np.array([-1.,1.,-1.,1.]),
                rotor_thrust_limit=BENCH_MAX_THRUST,flight_center_of_mass=np.zeros(3),
                estimated_com=com,parts=parts,ground_clearance=.095+com[2])


def viewer_xml(airframe):
    """Approximate F450 visual geometry only; the Python ODE computes motion."""
    def vec(x): return ' '.join(f'{v:.12g}' for v in x)
    c=airframe['estimated_com']; z=-c[2]
    arms=[]; props=[]
    for i,(x,y,h) in enumerate(airframe['rotor_positions'],1):
        arms.append(f'<geom type="capsule" fromto="0 0 {z} {x} {y} {z}" size=".012" rgba=".20 .22 .25 1"/>')
        arms.append(f'<geom type="cylinder" pos="{x} {y} {h-.012}" size=".014 .015" rgba=".45 .45 .48 1"/>')
        arms.append(f'<geom type="capsule" fromto="{x*.51} {y*.51} {z} {x*.51} {y*.51} {z-.095}" size=".005"/>')
        props.append(f'<body name="propeller{i}" mocap="true" pos="{x} {y} {h}"><geom type="capsule" fromto="-.1143 0 0 .1143 0 0" size=".005" rgba=".10 .10 .10 1"/><geom name="propeller_blur{i}" type="cylinder" size=".1143 .001" rgba=".5 .5 .5 .06"/></body>')
    return f'''<mujoco model="F450 symmetric visualization"><compiler angle="radian"/>
    <visual><global offwidth="1440" offheight="900"/></visual><worldbody>
    <light pos="0 0 4"/><geom type="plane" size="20 20 .1" rgba=".8 .8 .8 1"/>
    <body name="f450" pos="0 0 {airframe['ground_clearance']+.005}"><freejoint/>
    <inertial pos="0 0 0" mass="{airframe['mass']}" diaginertia="{vec(np.diag(airframe['inertia']))}"/>
    <geom type="cylinder" pos="0 0 {z}" size=".065 .012" rgba=".18 .19 .20 1"/>
    <geom type="box" pos="0 0 {z-.032}" size=".065 .035 .020" rgba=".15 .25 .50 1"/>
    {''.join(arms)}</body>{''.join(props)}</worldbody></mujoco>'''
