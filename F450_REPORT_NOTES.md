# AE352 final report revision notes

Do not reuse the X2 numerical results as F450 results. Run `python validate_f450.py --sensitivity` after applying the revision. Use the actual generated values in `output/f450_validation/results.json` and the plots in that directory. The repository contains the preliminary report PDF. Use these notes to update the final report source.

## Sections 2.1 and 2.3: configuration and parameters

The model uses the proposed F450-based quadrotor, with a nominal mass of 1.3698 kg from the component mass budget. The DJI F450 diagonal wheelbase is 0.450 m (manufacturer specifications: https://www-v1.dji.com/product/flame-wheel-arf/spec.html). The four rotor positions have equal horizontal offsets of 0.450/(2 sqrt(2)) = 0.159099 m and equal heights relative to the estimated center of mass. The rotor numbering and spin directions remain unchanged. The component locations and equivalent mass shapes are explicitly estimated in `f450_airframe.py`; central equipment is approximated using axisymmetric equivalent mass distributions. The inertia is a preliminary symmetric design estimate, not a measured tensor or a claim that all physical components are fourfold symmetric.

For component j with mass m_j, centroid r_j, and inertia I_j about its centroid, r_COM = sum(m_j r_j)/sum(m_j). Define d_j = r_j - r_COM. I = sum[I_j + m_j((d_j dot d_j) Identity - d_j d_j^T)]. The locked-rotor inertia includes the spin inertia of the four propeller/motor assemblies, and the existing effective inertia equation subtracts the four axial terms when computing coupled body acceleration. Report the calculated diagonal values and COM from results.json. Explain that the body axes are centered at the COM and the component coordinate plane is a convenient construction datum, not necessarily the COM. Clarify why Ixx = Iyy and cross products vanish for the idealized model. Move the symbolic equations ahead of the numerical parameter table if convenient, within the 2–5 page mathematical section limit.

Retain the SunnySky X2212-III and APC 9x4.5E references. kT is fitted to the SunnySky bench thrust data; kQ is now fitted to APC predicted static shaft torque Pshaft/omega at 4000–8000 rpm using the existing through-origin fit. Distinguish manufacturer predictions from measurements. Report the actual updated coefficients from JSON. The nominal battery is 11.1 V, 8.0 Ah, with 80% usable capacity (71.04 Wh). The maximum thrust allocation is bounded by the highest reported SunnySky bench thrust, 0.785 kgf ≈ 7.70 N per rotor; this is not a certified operating limit. The existing DC-equivalent motor limits remain assumptions. Explain the 1 m/s average speed requirement vs. the higher instantaneous peak caused by accelerating and decelerating during a 5 s leg.

## Section 2.6: allocation

Keep Eq. (11), replace both 0.18 and 0.14 m moment arms with L = 0.159099 m. Define kT, kQ, rotor speed omega_i, thrust T_i, rotor torque Q_i, body yaw reaction s_i, and applied shaft torque tau_m,i. State that the allocation relation is steady-state; the full ODE uses the actual motor shaft torque reactions during spin changes.

## Section 2.9: controller equations and gains

Use the following equations with the same variables and sign conventions as the existing code. Define e_p = p_ref - p and e_v = v_ref - v; the position and velocity vectors are inertial. For horizontal acceleration a_xy = clip(a_ref,xy + Kp e_p,xy + Kd e_v,xy, -3, 3). Altitude uses a_z = clip(a_ref,z + 12 e_z + 6 e_vz, -3, 3), and thrust multiplier lambda = 1 + clip(b, -0.4g, 0.4g)/g. The altitude bias state integrates b_dot = 8 e_z only when the vertical speed error is no more than 0.2 m/s and the acceleration/bias saturations would not be driven farther into saturation; otherwise b_dot = 0. For desired inertial force direction f = a + g e3, commanded total thrust = lambda m ||f||. Rotate f by Rz(-psi_ref) to obtain f_yaw. Desired roll = asin(clip(-f_yaw,y/||f||,-0.5,0.5)); pitch = atan2(f_yaw,x, f_yaw,z). Desired yaw is zero for the circle and is the maneuver's yaw reference during PG3. Attitude angular acceleration is K_angle (eta_ref - eta) - K_rate Omega_b, with wrapped yaw error and added yaw feedforward 6 psi_ref_dot + psi_ref_ddot for PG3. Requested body moments = I alpha_des + Omega_b cross (I Omega_b), clipped to ±0.15 N m for roll/pitch and ±0.04 N m for yaw. Allocate motor thrusts using Eq. (11), then omega_ref,i = sqrt(T_ref,i/kT). Eq. (16) remains the rotor speed controller. Hover uses equal allocated thrust and does not have lateral or attitude correction; only the nominal symmetric hover is demonstrated. Circle and maneuver use full position/attitude feedback. Explain controller clipping and integration settings, not just the gains.

| Gain | Hover | Circle | Maneuver |
|---|---|---|---|
| Horizontal position Kp (s^-2) | none | 1.8 | 4.0 |
| Horizontal velocity Kd (s^-1) | none | 2.8 | 4.0 |
| Altitude Kp (s^-2) | 12 | 12 | 12 |
| Altitude Kd (s^-1) | 6 | 6 | 6 |
| Altitude bias Ki (s^-3) | 8 | 8 | 8 |
| Attitude K_angle (s^-2) | none | [18,18,12] | [80,80,12] |
| Body rate K_rate (s^-1) | none | [8,8,6] | [16,16,6] |
| Rotor speed Komega (s^-1) | 25 | 35 | 35 |

## Results (3–5 pages)

Use the new six-DOF plots, electrical histories, XY and 3D paths, and validation table. Report numerical tracking tolerances as your own choices, not instructor-specified values. PG1: verify t=12–132 s. PG2: verify t=10–70 s; airborne initial condition is permitted by the rubric. PG3: revised reference descends from 1 m at t=32 s to -0.02 m at 252 s, so the physical flight must contact the ground before the reference ends; the ground constraint prevents penetration. The maximum commanded descent is 1.875*1.02/220 ≈ 0.00869 m/s; only report the actual measured maximum and incoming touchdown speed after checking the generated results. The ground model represents the supported pose as z=0 (COM displacement rather than absolute rotor height). The viewer is an approximate F450 illustration, not CAD or a separate physical simulation. After the first confirmed landing contact, the motor drives open, shaft torque and winding current drop to zero, and vertical ground support stays active. The avionics load continues to draw power. The rotor speeds decay under aerodynamic torque; landing gear compliance and friction remain unmodeled.

Include a compact table of actual peak shaft torque, winding current, battery current, rotor thrust, and consumed energy for each flight with applicable limits. The battery label indicates 25C × 8 Ah = 200 A; this is not the limit of the whole power path. The Holybro PM02 V3 manufacturer lists the preinstalled XT60/wires at 30 A continuous and 60 A burst (<60 s), so check both current and sampled contiguous time above 30 A. https://holybro.com/collections/power-modules-pdbs/products/pm02-v3-12s-power-module. Validate wiring, ESC, connector and distribution ratings for the actual build; these numerical checks are not thermal certification. No unsupported claim that every physical component has been verified. Compare the fixed-controller +5% mass, -5% kT, 10.5 V scenarios, including any failed checks. Wind and body drag are optional per the instructor; this sensitivity study addresses nonideal parameters without introducing unsupported aerodynamic data. Do not claim physical accuracy from numerical convergence alone.

## Reporting requirements and Reality Check

- RR3: define each symbol when first introduced, especially I, Ieff, Hr, si, Jr, Kt, KV, Rm, I0, Ia, Ii, Vi, Pe, eta_ESC, fu, Komega, controller gains, state and reference variables. A nomenclature table is optional.
- RR1: preserve all required sections and page limits (intro 0.5–2, model 2–5, results 3–5, contributions max 1). RR2: 11 pt body, 1.0 line spacing. RR4: regenerate plots. RR5: link to the final validated GitHub branch or merged repository.
- Reality Check: retain the complete proposed parts list and clarify wiring/hardware estimates. Costs are not required. Remove the contributions statement that costs were compiled unless you actually include them. Do not claim measurements or contributions that were not performed.
- Final file: Team 17 Final Report.pdf; due December 11, 2026 at 11:59 pm CT. Confirm all required peer reviews were submitted. Follow course AI/SI policy.


## Reproduce the branch results

- Install NumPy, SciPy, and Matplotlib for the simulations. Add MuJoCo and Pillow for snapshots and replay.
- Run `python validate_f450.py --sensitivity` to regenerate the three trajectory files, six-DOF and electrical plots, path plots, and the validation report. The script exits with an error if a model, nominal, or requested sensitivity check fails.
- Run `python takeoff.py`, `python circular.py`, and `python maneuver.py` to regenerate the corresponding root-level plots.
- Render a snapshot with `python view_flights.py --flight 3 --snapshot flight.png --snapshot-time 24`. For interactive playback on macOS, use `mjpython view_flights.py --flight 3 --speed 4`.
- Use [VALIDATION.md](output/f450_validation/VALIDATION.md) and [results.json](output/f450_validation/results.json) for the current numerical evidence. The earlier draft PDF, results archive, and `output/validation/` files document the prior X2 model.

ER1 and ER2 are checked through the equations of motion and model checks. ER3 is assessed against the three flight goals and the usable pack energy. ER4 is supported at the design level by the documented hardware, mass range, propeller spacing, and simulated loads. Component placement, complete power-path ratings, motor parameters, and battery behavior still need physical verification. DJI lists an F450 takeoff weight of 0.8–1.6 kg.
