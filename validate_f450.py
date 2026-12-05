"""Regenerate evidence for the F450 model; run from the revised repo.
Numerical tests are not hardware validation. Tolerances are engineering choices.
"""
import argparse, json
from pathlib import Path
from dataclasses import replace
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import parameters as p
from model_config import DEFAULT_MODEL as model
from f450_airframe import WHEELBASE, PACK_CONTINUOUS_A, POWER_PATH_CONTINUOUS_A, POWER_PATH_BURST_A
from energy import energy_history
from dynamics import state_derivative
from motor import motor_operating_point
import takeoff, circular, maneuver

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'output/f450_validation'


def verify_model():
    positions = p.rotor_positions
    inertia = p.inertia
    mass = p.mass
    quarter_turn = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    stopped = np.zeros(16)
    hover = stopped.copy()
    hover[12:] = p.hover_omega
    torque = np.full(4, p.kq * p.hover_omega**2)
    balanced = state_derivative(0, hover, torque)
    checks = {
        "f450_wheelbase": np.allclose(np.linalg.norm(positions[:2] - positions[2:], axis=1),
                                     WHEELBASE, atol=1e-12, rtol=0),
        "fourfold_rotor_placement": np.allclose(positions @ quarter_turn.T,
                                               np.roll(positions, -1, axis=0), atol=1e-12, rtol=0),
        "alternating_rotor_spin": np.array_equal(p.yaw_reaction_signs, [-1, 1, -1, 1]),
        "centered_and_symmetric_inertia": (
            np.allclose(p.airframe["estimated_com"][:2], 0, atol=1e-12, rtol=0)
            and np.allclose(quarter_turn @ inertia @ quarter_turn.T, inertia, atol=1e-12, rtol=0)
            and np.min(np.linalg.eigvalsh(inertia - np.diag([0, 0, 4 * p.rotor_inertia]))) > 0
        ),
        "er1_gravity_and_four_rotor_hover": (
            np.allclose(state_derivative(0, stopped, np.zeros(4))[3:6], [0, 0, -p.gravity])
            and np.allclose(balanced, 0, atol=1e-10, rtol=0)
        ),
        "er2_motor_spinup_and_thrust": (
            state_derivative(0, stopped, [.1, 0, 0, 0])[12] > 0
            and state_derivative(0, hover, np.zeros(4), motors_enabled=False)[12] < 0
            and state_derivative(0, hover * 1.02, torque)[5] > 0
            and np.all(np.abs(state_derivative(0, np.r_[stopped[:12], p.hover_omega * np.array(
                [1.1, 1, 1, 1])], torque)[9:11]) > 0)
        ),
        "er4_assignment_mass_range": .1 <= mass <= 10,
        "er4_dji_f450_takeoff_mass_range": .8 <= mass <= 1.6,
        "er4_positive_propeller_clearance": WHEELBASE / np.sqrt(2) > 2 * .1143,
    }
    for bus_voltage in (model.battery_voltage, 10.5):
        _, current, voltage = motor_operating_point(hover[12:], np.full(4, 1.0), bus_voltage)
        checks[f"motor_current_and_back_emf_limits_{bus_voltage:g}v"] = (
            np.all(current <= model.motor_current_limit)
            and np.all(voltage <= bus_voltage + 1e-12)
            and np.all(current > 0)
        )
    return {name: bool(passed) for name, passed in checks.items()}


def evaluate(name, sol, plant, *, save=False):
    t=sol.t; s=sol.y; x,y,z,vx,vy,vz,roll,pitch,yaw=s[:9]
    electrical=energy_history(t,s,sol.torque_requests,model=plant,motors_enabled=sol.motors_enabled)
    checks={}
    def check(label,value,limit):
        value=float(value); limit=float(limit)
        checks[label]=dict(value=value,limit=limit,passed=bool(np.isfinite(value) and value<=limit+1e-10))
    def maximum(a): return float(np.max(np.abs(a)))
    def window(a,b): return (t>=a-1e-10)&(t<=b+1e-10)
    def at(a): return sol.sol(a)
    def sample(row,a): return float(at(a)[row])
    def error(a,target): return maximum(a-target)
    energy=float(electrical['energy_used_wh'][-1]); bus=electrical['battery_current']; rotor=s[12:16]
    check('energy_wh',energy,plant.battery_usable_energy)
    check('decreasing_energy_wh',max(0.,-float(np.min(np.diff(electrical['energy_used_wh'])))),0)
    check('peak_winding_current_a',maximum(electrical['winding_currents']),plant.motor_current_limit)
    check('peak_shaft_torque_nm',maximum(electrical['applied_torques']),plant.motor_torque_limit)
    check('peak_terminal_voltage_v',maximum(electrical['terminal_voltages']),plant.battery_voltage)
    check('peak_rotor_thrust_n',maximum(plant.kf*rotor**2),plant.rotor_thrust_limit)
    check('peak_battery_current_pack_a',maximum(bus),PACK_CONTINUOUS_A)
    check('peak_battery_current_wiring_a',maximum(bus),POWER_PATH_BURST_A)
    # Conservative sampled contiguous time above the connector continuous rating.
    # Add one sample interval at each end to bound duration on this output grid.
    mask=bus>POWER_PATH_CONTINUOUS_A; edges=np.diff(np.r_[False,mask,False].astype(int))
    starts=np.where(edges==1)[0]; ends=np.where(edges==-1)[0]
    above=max((t[min(b,len(t)-1)]-t[max(a-1,0)] for a,b in zip(starts,ends)),default=0.)
    check('longest_sampled_wiring_over_30A_s',above,59.9)
    check('ground_penetration_m',max(0.,-float(z.min())),.001)
    check('negative_rotor_speed_rad_s',max(0.,-float(rotor.min())),1e-8)
    check('absolute_pitch_rad',maximum(pitch),np.deg2rad(80))
    speed=np.hypot(vx,vy)
    metrics=dict(duration_s=float(t[-1]-t[0]),energy_wh=energy,usable_remaining_wh=float(plant.battery_usable_energy-energy),peak_battery_current_a=maximum(bus),peak_rotor_speed_rpm=maximum(rotor)*60/(2*np.pi),contact_events=sol.contacts)
    if name=='hover':
        m=window(12,132)
        check('hover_duration_shortfall_s',max(0,120-(t[m][-1]-t[m][0])),0)
        check('hover_height_error_m',error(z[m],1),.02)
        check('hover_horizontal_error_m',maximum(np.hypot(x[m],y[m])),.02)
        check('hover_speed_m_s',maximum(np.linalg.norm(s[3:6,m],axis=0)),.02)
    elif name=='circle':
        m=window(10,70)
        check('circle_duration_shortfall_s',max(0,60-(t[m][-1]-t[m][0])),0)
        check('circle_radius_error_m',error(np.hypot(x[m],y[m]),2),.05)
        check('circle_altitude_error_m',error(z[m],1),.02)
        check('circle_speed_error_m_s',error(speed[m],.5),.02)
    else:
        check('takeoff_horizontal_drift_m',maximum(np.hypot(x[t<=6],y[t<=6])),.02)
        check('takeoff_height_error_m',abs(sample(2,9)-1),.02)
        for i,(a,b,along,cross,cross_target) in enumerate([(9,14,0,1,0),(24,29,1,0,5)],1):
            distance=sample(along,b)-sample(along,a)
            metrics[f'leg_{i}_distance_m']=distance;metrics[f'leg_{i}_average_speed_m_s']=distance/5
            check(f'leg_{i}_distance_error_m',abs(distance-5),.05)
            check(f'leg_{i}_speed_error_m_s',abs(distance/5-1),.02)
            m=window(a,b)
            check(f'leg_{i}_height_error_m',error(z[m],1),.02)
            check(f'leg_{i}_cross_track_error_m',error(s[cross,m],cross_target),.05)
        for a in (16.5,23,31.5):check(f'hover_stop_speed_at_{a}_s',np.linalg.norm(at(a)[3:6]),.02)
        yaw_change=np.degrees(sample(8,24)-sample(8,17));metrics['left_yaw_deg']=yaw_change
        check('left_yaw_error_deg',abs(yaw_change-90),1)
        early=[c for c in sol.contacts if c['time_s']<32]
        contacts=[c for c in sol.contacts if c['time_s']>=32]
        check('early_contact_count',len(early),0)
        check('missing_touchdown',int(not contacts),0)
        if contacts:
            check('incoming_touchdown_speed_m_s',max(abs(c['vertical_speed_before_m_s']) for c in contacts),.01)
            check('landing_contact_count_error',abs(len(contacts)-1),0)
            check('missing_motor_cutoff',int(sol.landing_time != contacts[0]['time_s']),0)
            check('missing_disarmed_samples',int(np.all(sol.motors_enabled)),0)
            if np.any(~sol.motors_enabled):
                disarmed = ~sol.motors_enabled
                check('post_touchdown_winding_current_a',maximum(electrical['winding_currents'][disarmed]),0)
                check('post_touchdown_altitude_m',maximum(z[disarmed]),1e-9)
                check('post_touchdown_vertical_speed_m_s',maximum(vz[disarmed]),1e-9)
        check('max_descent_speed_m_s',max(maximum(vz[t>=32]),max((abs(c['vertical_speed_before_m_s']) for c in contacts),default=0)),.01)
        check('final_height_m',abs(z[-1]),.001)
        check('final_vertical_speed_m_s',abs(vz[-1]),.01)
        check('landing_horizontal_drift_m',maximum(np.hypot(x[t>=32]-sample(0,32),y[t>=32]-sample(1,32))),.02)
    if save:
        np.savez(ROOT/(name+'_trajectory.npz'),model_id='f450-symmetric-v1',time=t,state=s,altitude_bias=sol.altitude_bias,torque_requests=sol.torque_requests,motors_enabled=sol.motors_enabled)
        np.savez(OUT/(name+'_electrical.npz'),time=t,motors_enabled=sol.motors_enabled,**electrical)
        fig,axs=plt.subplots(3,2,figsize=(10,7),sharex=True)
        for j,label in enumerate(['x (m)','y (m)','z (m)']):
            axs[j,0].plot(t,s[j]);axs[j,0].set_ylabel(label)
            axs[j,1].plot(t,np.degrees(s[6+j]));axs[j,1].set_ylabel(['Roll (deg)','Pitch (deg)','Yaw (deg)'][j])
        for ax in axs.flat:ax.grid(alpha=.3)
        for ax in axs[-1]:ax.set_xlabel('Time (s)')
        fig.tight_layout();fig.savefig(OUT/(name+'_6dof.png'),dpi=200);plt.close(fig)
        fig,axs=plt.subplots(3,2,figsize=(11,7),sharex=True)
        series=[(rotor.T,'Rotor speed (rad/s)',None),(electrical['applied_torques'],'Shaft torque (N m)',plant.motor_torque_limit),(electrical['winding_currents'],'Winding current (A)',plant.motor_current_limit),(bus,'Battery current (A)',POWER_PATH_CONTINUOUS_A),(electrical['energy_used_wh'],'Energy used (Wh)',None),(vz,'Vertical speed (m/s)',None)]
        for ax,(values,label,limit) in zip(axs.flat,series):
            ax.plot(t,values);ax.set_ylabel(label);ax.grid(alpha=.3)
            if limit is not None:ax.axhline(limit,ls='--',color='red')
            if name=='maneuver' and label=='Vertical speed (m/s)':ax.axhline(-.01,ls='--',color='red');ax.set_xlim(0,t[-1])
        for ax in axs[-1]:ax.set_xlabel('Time (s)')
        fig.tight_layout();fig.savefig(OUT/(name+'_electrical.png'),dpi=200);plt.close(fig)
        if name in ('circle','maneuver'):
            fig=plt.figure(figsize=(10,4));ax=fig.add_subplot(121);az=fig.add_subplot(122,projection='3d')
            ax.plot(x,y,label='Simulated');az.plot(x,y,z,label='Simulated')
            if name=='circle':
                theta=np.linspace(0,2*np.pi,300);xx=2*np.cos(theta);yy=2*np.sin(theta);zz=np.ones_like(xx)
            else:xx=[0,0,5,5,5];yy=[0,0,0,5,5];zz=[0,1,1,1,0]
            ax.plot(xx,yy,'--',label='Target');az.plot(xx,yy,zz,'--',label='Target');ax.set_aspect('equal');ax.set_xlabel('x (m)');ax.set_ylabel('y (m)');az.set_xlabel('x (m)');az.set_ylabel('y (m)');az.set_zlabel('z (m)');ax.legend();az.legend();fig.tight_layout();fig.savefig(OUT/(name+'_path.png'),dpi=200);plt.close(fig)
    return dict(metrics=metrics,checks=checks,passed=all(c['passed'] for c in checks.values()))


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--sensitivity',action='store_true');args=parser.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    flights={'hover':takeoff.simulate,'circle':circular.simulate,'maneuver':maneuver.simulate}
    report={'model_id':'f450-symmetric-v1','mass_kg':p.mass,'rotor_positions_m':p.rotor_positions.tolist(),'locked_inertia_kg_m2':p.inertia.tolist(),'center_of_mass_from_frame_m':p.airframe['estimated_com'].tolist(),'kf':p.kf,'kq':p.kq,'rotor_inertia':p.rotor_inertia,'hover_omega_rad_s':p.hover_omega,'battery_usable_wh':model.battery_usable_energy,'nominal':{},'sensitivity':{}}
    report['model_checks'] = verify_model()
    for name,sim in flights.items():
        print('Nominal',name,flush=True);sol=sim();report['nominal'][name]=evaluate(name,sol,model,save=True)
        print('Passed:',report['nominal'][name]['passed'],flush=True)
    if args.sensitivity:
        # One change at a time. Controllers retain the nominal parameters.
        variants={'mass_plus_5pct':replace(model,mass=model.mass*1.05),'kf_minus_5pct':replace(model,kf=model.kf*.95),'voltage_10_5v':replace(model,battery_voltage=10.5)}
        for case,plant in variants.items():
            report['sensitivity'][case]={}
            for name,sim in flights.items():
                print(case,name,flush=True);report['sensitivity'][case][name]=evaluate(name,sim(model=plant),plant)
    (OUT/'results.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    lines=['# F450 numerical verification','', 'Model parameters are estimated, not flight-identified. The limits and tolerances are engineering choices except the assignment targets. Peak values are sampled, not continuous-time certified.','', '| Flight | Energy (Wh) | Peak motor torque (N m) | Peak winding current (A) | Peak battery current (A) | Pass |','|---|---:|---:|---:|---:|---|']
    for name,r in report['nominal'].items():
        c=r['checks'];m=r['metrics'];lines.append(f"| {name} | {m['energy_wh']:.3f} | {c['peak_shaft_torque_nm']['value']:.5f} | {c['peak_winding_current_a']['value']:.3f} | {m['peak_battery_current_a']:.3f} | {r['passed']} |")
    lines += ['', '## Geometry and model checks', '', '| Check | Pass |', '|---|---|']
    lines += [f'| {name} | {passed} |' for name, passed in report['model_checks'].items()]
    groups = [('Nominal',report['nominal']),*report['sensitivity'].items()]
    for group,results in groups:
        for name,r in results.items():
            lines+=['',f'## {group}: {name}', '', '| Check | Measured | Limit | Pass |','|---|---:|---:|---|']
            for key,c in r['checks'].items():lines.append(f"| {key} | {c['value']:.8g} | {c['limit']:.8g} | {c['passed']} |")
            lines+=['',f"Metrics: `{json.dumps(r['metrics'])}`"]
    (OUT/'VALIDATION.md').write_text('\n'.join(lines)+'\n')
    if not all(report['model_checks'].values()) or not all(
        result['passed'] for _, results in groups for result in results.values()
    ):
        raise SystemExit('At least one model or flight check failed. See the generated validation report.')
    print('All model and flight checks passed.')

if __name__=='__main__':main()
