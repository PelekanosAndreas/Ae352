# AE352 numerical validation

Numerical model verification; parameter identification and physical flight validation remain open.

Tolerances are declared engineering choices; they are not supplied by the assignment.

Unit tests passed: 36.

## Hover: PASS

| Check | Measured | Limit | Result |
|---|---:|---:|---|
| Nonnegative rotor speeds | 0 rad/s below zero | 1e-08 | PASS |
| Pitch stays clear of Euler singularity | 0 rad | 1.39626 | PASS |
| Motor current | 15.9938 A | 20 | PASS |
| Motor terminal voltage | 7.913 V | 11.55 | PASS |
| Applied shaft torque | 0.15 N m | 0.15 | PASS |
| Rotor thrust | 4.24326 N | 13 | PASS |
| Battery usable energy | 8.81663 Wh | 75.768 | PASS |
| Ground penetration | 0 m | 0.001 | PASS |
| Hover duration shortfall | 0 s | 1e-09 | PASS |
| Hover height error | 6.46633e-09 m | 0.02 | PASS |
| Hover horizontal displacement | 0 m | 0.02 | PASS |
| Hover speed | 1.03102e-08 m/s | 0.02 | PASS |

Integration convergence: `{'max_position_difference_m': 7.979463835239287e-07, 'max_angle_difference_rad': 0.0}`.

## Circle: PASS

| Check | Measured | Limit | Result |
|---|---:|---:|---|
| Nonnegative rotor speeds | 0 rad/s below zero | 1e-08 | PASS |
| Pitch stays clear of Euler singularity | 0.0220668 rad | 1.39626 | PASS |
| Motor current | 7.49629 A | 20 | PASS |
| Motor terminal voltage | 6.85952 V | 11.55 | PASS |
| Applied shaft torque | 0.0671987 N m | 0.15 | PASS |
| Rotor thrust | 3.25824 N | 13 | PASS |
| Battery usable energy | 5.34241 Wh | 75.768 | PASS |
| Ground penetration | 0 m | 0.001 | PASS |
| Circle duration shortfall | 0 s | 1e-09 | PASS |
| Circle radius error | 0.00269199 m | 0.05 | PASS |
| Circle height error | 1.15274e-06 m | 0.02 | PASS |
| Circle speed error | 0.000682394 m/s | 0.02 | PASS |

Integration convergence: `{'max_position_difference_m': 3.2318592246838307e-12, 'max_angle_difference_rad': 3.0646714705643684e-10}`.

## Maneuver: PASS

| Check | Measured | Limit | Result |
|---|---:|---:|---|
| Nonnegative rotor speeds | 0 rad/s below zero | 1e-08 | PASS |
| Pitch stays clear of Euler singularity | 0.143266 rad | 1.39626 | PASS |
| Motor current | 8.14419 A | 20 | PASS |
| Motor terminal voltage | 7.27219 V | 11.55 | PASS |
| Applied shaft torque | 0.073512 N m | 0.15 | PASS |
| Rotor thrust | 3.63627 N | 13 | PASS |
| Battery usable energy | 16.1633 Wh | 75.768 | PASS |
| Ground penetration | 0 m | 0.001 | PASS |
| Unexpected touchdown before landing | 0 contacts | 0 | PASS |
| First leg distance error | 0.0241205 m | 0.05 | PASS |
| First leg mean speed error | 0.0048241 m/s | 0.02 | PASS |
| First leg height error | 0.00203176 m | 0.02 | PASS |
| First leg cross-track error | 3.86309e-14 m | 0.05 | PASS |
| Second leg distance error | 0.0241203 m | 0.05 | PASS |
| Second leg mean speed error | 0.00482405 m/s | 0.02 | PASS |
| Second leg height error | 0.00201769 m | 0.02 | PASS |
| Second leg cross-track error | 7.34331e-06 m | 0.05 | PASS |
| Stop speed at 16.5 s | 0.00347308 m/s | 0.02 | PASS |
| Stop speed at 23 s | 3.72612e-05 m/s | 0.02 | PASS |
| Stop speed at 31.5 s | 0.00347313 m/s | 0.02 | PASS |
| Left yaw turn error | 0.0182368 deg | 1 | PASS |
| Vertical takeoff horizontal drift | 3.50061e-14 m | 0.02 | PASS |
| Takeoff final height error | 0.000498502 m | 0.02 | PASS |
| Maximum landing descent speed | 0.00892857 m/s | 0.01 | PASS |
| Final touchdown height | 6.51616e-10 m | 0.001 | PASS |
| Final vertical speed | 7.86426e-12 m/s | 0.01 | PASS |
| Vertical landing horizontal drift | 0.000899471 m | 0.02 | PASS |

Integration convergence: `{'max_position_difference_m': 8.150113064431252e-07, 'max_angle_difference_rad': 1.1864521298685093e-06}`.

## Limits of the evidence

- The circle starts airborne with its prescribed initial velocity; its takeoff transition is not included.
- Ground support is a frictionless unilateral normal constraint; touchdown speed is checked before inelastic projection. Landing-gear geometry and motor disarming are not modeled.
- Each demonstration starts with a full nominal battery. Fixed voltage, 80% usable capacity, 95% ESC efficiency, and a 30 W electronics load are assumptions.
- Inertia, rotor inertia, and aerodynamic torque coefficients remain estimates. Numerical passes do not validate hardware or establish ER4 by themselves.
