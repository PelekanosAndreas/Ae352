# F450 numerical verification

Model parameters are estimated, not flight-identified. The limits and tolerances are engineering choices except the assignment targets. Peak values are sampled, not continuous-time certified.

| Flight | Energy (Wh) | Peak motor torque (N m) | Peak winding current (A) | Peak battery current (A) | Pass |
|---|---:|---:|---:|---:|---|
| hover | 7.526 | 0.12083 | 13.000 | 39.536 | True |
| circle | 4.561 | 0.05429 | 6.172 | 18.501 | True |
| maneuver | 12.929 | 0.05642 | 6.391 | 18.868 | True |

## Geometry and model checks

| Check | Pass |
|---|---|
| f450_wheelbase | True |
| fourfold_rotor_placement | True |
| alternating_rotor_spin | True |
| centered_and_symmetric_inertia | True |
| er1_gravity_and_four_rotor_hover | True |
| er2_motor_spinup_and_thrust | True |
| er4_assignment_mass_range | True |
| er4_dji_f450_takeoff_mass_range | True |
| er4_positive_propeller_clearance | True |
| motor_current_and_back_emf_limits_11.1v | True |
| motor_current_and_back_emf_limits_10.5v | True |

## Nominal: hover

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 7.5257443 | 71.04 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 13 | 13 | True |
| peak_shaft_torque_nm | 0.12082783 | 0.15 | True |
| peak_terminal_voltage_v | 7.8899947 | 11.1 | True |
| peak_rotor_thrust_n | 4.3867207 | 7.70085 | True |
| peak_battery_current_pack_a | 39.535662 | 200 | True |
| peak_battery_current_wiring_a | 39.535662 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0.1 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0 | 1.3962634 | True |
| hover_duration_shortfall_s | 0 | 0 | True |
| hover_height_error_m | 6.5322175e-09 | 0.02 | True |
| hover_horizontal_error_m | 0 | 0.02 | True |
| hover_speed_m_s | 9.3949371e-09 | 0.02 | True |

Metrics: `{"duration_s": 132.0, "energy_wh": 7.52574427864831, "usable_remaining_wh": 63.514255721351695, "peak_battery_current_a": 39.53566155533669, "peak_rotor_speed_rpm": 7025.2045238183055, "contact_events": []}`

## Nominal: circle

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 4.5605881 | 71.04 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 6.1716988 | 13 | True |
| peak_shaft_torque_nm | 0.054291637 | 0.15 | True |
| peak_terminal_voltage_v | 6.8410953 | 11.1 | True |
| peak_rotor_thrust_n | 3.3632167 | 7.70085 | True |
| peak_battery_current_pack_a | 18.500772 | 200 | True |
| peak_battery_current_wiring_a | 18.500772 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0.02206683 | 1.3962634 | True |
| circle_duration_shortfall_s | 0 | 0 | True |
| circle_radius_error_m | 0.0026921374 | 0.05 | True |
| circle_altitude_error_m | 1.1539532e-06 | 0.02 | True |
| circle_speed_error_m_s | 0.00068195143 | 0.02 | True |

Metrics: `{"duration_s": 80.0, "energy_wh": 4.560588076953966, "usable_remaining_wh": 66.47941192304604, "peak_battery_current_a": 18.50077245668855, "peak_rotor_speed_rpm": 6151.292892227402, "contact_events": []}`

## Nominal: maneuver

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 12.929245 | 71.04 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 6.3905702 | 13 | True |
| peak_shaft_torque_nm | 0.056424359 | 0.15 | True |
| peak_terminal_voltage_v | 7.0161776 | 11.1 | True |
| peak_rotor_thrust_n | 3.5296099 | 7.70085 | True |
| peak_battery_current_pack_a | 18.86754 | 200 | True |
| peak_battery_current_wiring_a | 18.86754 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0.14326562 | 1.3962634 | True |
| takeoff_horizontal_drift_m | 2.8313796e-16 | 0.02 | True |
| takeoff_height_error_m | 3.9924078e-05 | 0.02 | True |
| leg_1_distance_error_m | 0.024120481 | 0.05 | True |
| leg_1_speed_error_m_s | 0.0048240962 | 0.02 | True |
| leg_1_height_error_m | 0.0020322782 | 0.02 | True |
| leg_1_cross_track_error_m | 2.123152e-13 | 0.05 | True |
| leg_2_distance_error_m | 0.024120497 | 0.05 | True |
| leg_2_speed_error_m_s | 0.0048240994 | 0.02 | True |
| leg_2_height_error_m | 0.0020180916 | 0.02 | True |
| leg_2_cross_track_error_m | 1.3814584e-05 | 0.05 | True |
| hover_stop_speed_at_16.5_s | 0.0034731304 | 0.02 | True |
| hover_stop_speed_at_23_s | 4.238647e-07 | 0.02 | True |
| hover_stop_speed_at_31.5_s | 0.0034732685 | 0.02 | True |
| left_yaw_error_deg | 0.0041569798 | 1 | True |
| early_contact_count | 0 | 0 | True |
| missing_touchdown | 0 | 0 | True |
| incoming_touchdown_speed_m_s | 0.0018802615 | 0.01 | True |
| landing_contact_count_error | 0 | 0 | True |
| missing_motor_cutoff | 0 | 0 | True |
| missing_disarmed_samples | 0 | 0 | True |
| post_touchdown_winding_current_a | 0 | 0 | True |
| post_touchdown_altitude_m | 0 | 1e-09 | True |
| post_touchdown_vertical_speed_m_s | 0 | 1e-09 | True |
| max_descent_speed_m_s | 0.0086931818 | 0.01 | True |
| final_height_m | 0 | 0.001 | True |
| final_vertical_speed_m_s | 0 | 0.01 | True |
| landing_horizontal_drift_m | 0.00089949508 | 0.02 | True |

Metrics: `{"duration_s": 252.0, "energy_wh": 12.929244748443198, "usable_remaining_wh": 58.11075525155681, "peak_battery_current_a": 18.867540445585966, "peak_rotor_speed_rpm": 6301.621744875434, "contact_events": [{"time_s": 222.4526858300145, "vertical_speed_before_m_s": -0.0018802614775584835, "normal_impulse_n_s": 0.002575582171959611}], "leg_1_distance_m": 4.975879518835073, "leg_1_average_speed_m_s": 0.9951759037670145, "leg_2_distance_m": 4.975879503091902, "leg_2_average_speed_m_s": 0.9951759006183805, "left_yaw_deg": 89.99584302018371}`

## mass_plus_5pct: hover

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 7.9928529 | 71.04 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 13 | 13 | True |
| peak_shaft_torque_nm | 0.12082783 | 0.15 | True |
| peak_terminal_voltage_v | 7.8899946 | 11.1 | True |
| peak_rotor_thrust_n | 4.3867208 | 7.70085 | True |
| peak_battery_current_pack_a | 39.535662 | 200 | True |
| peak_battery_current_wiring_a | 39.535662 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0.1 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0 | 1.3962634 | True |
| hover_duration_shortfall_s | 0 | 0 | True |
| hover_height_error_m | 8.1226213e-08 | 0.02 | True |
| hover_horizontal_error_m | 0 | 0.02 | True |
| hover_speed_m_s | 1.143876e-07 | 0.02 | True |

Metrics: `{"duration_s": 132.0, "energy_wh": 7.992852862275686, "usable_remaining_wh": 63.04714713772432, "peak_battery_current_a": 39.53566155533669, "peak_rotor_speed_rpm": 7025.204533746696, "contact_events": []}`

## mass_plus_5pct: circle

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 4.8441143 | 71.04 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 6.6052644 | 13 | True |
| peak_shaft_torque_nm | 0.058516379 | 0.15 | True |
| peak_terminal_voltage_v | 7.0594687 | 11.1 | True |
| peak_rotor_thrust_n | 3.5701579 | 7.70085 | True |
| peak_battery_current_pack_a | 20.159341 | 200 | True |
| peak_battery_current_wiring_a | 20.159341 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0.021402528 | 1.3962634 | True |
| circle_duration_shortfall_s | 0 | 0 | True |
| circle_radius_error_m | 0.002684306 | 0.05 | True |
| circle_altitude_error_m | 1.2474806e-06 | 0.02 | True |
| circle_speed_error_m_s | 0.00067140974 | 0.02 | True |

Metrics: `{"duration_s": 80.0, "energy_wh": 4.844114337360846, "usable_remaining_wh": 66.19588566263916, "peak_battery_current_a": 20.159340980476628, "peak_rotor_speed_rpm": 6337.714789849953, "contact_events": []}`

## mass_plus_5pct: maneuver

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 13.715058 | 71.04 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 6.6654473 | 13 | True |
| peak_shaft_torque_nm | 0.059102812 | 0.15 | True |
| peak_terminal_voltage_v | 7.1935411 | 11.1 | True |
| peak_rotor_thrust_n | 3.6985309 | 7.70085 | True |
| peak_battery_current_pack_a | 20.460995 | 200 | True |
| peak_battery_current_wiring_a | 20.460995 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0.14326618 | 1.3962634 | True |
| takeoff_horizontal_drift_m | 2.5683625e-16 | 0.02 | True |
| takeoff_height_error_m | 3.7702669e-05 | 0.02 | True |
| leg_1_distance_error_m | 0.02412269 | 0.05 | True |
| leg_1_speed_error_m_s | 0.004824538 | 0.02 | True |
| leg_1_height_error_m | 0.0020358936 | 0.02 | True |
| leg_1_cross_track_error_m | 1.5420872e-13 | 0.05 | True |
| leg_2_distance_error_m | 0.024122685 | 0.05 | True |
| leg_2_speed_error_m_s | 0.004824537 | 0.02 | True |
| leg_2_height_error_m | 0.00202065 | 0.02 | True |
| leg_2_cross_track_error_m | 1.3180352e-05 | 0.05 | True |
| hover_stop_speed_at_16.5_s | 0.0034728724 | 0.02 | True |
| hover_stop_speed_at_23_s | 4.1885592e-07 | 0.02 | True |
| hover_stop_speed_at_31.5_s | 0.00347279 | 0.02 | True |
| left_yaw_error_deg | 0.0043108195 | 1 | True |
| early_contact_count | 0 | 0 | True |
| missing_touchdown | 0 | 0 | True |
| incoming_touchdown_speed_m_s | 0.0018802615 | 0.01 | True |
| landing_contact_count_error | 0 | 0 | True |
| missing_motor_cutoff | 0 | 0 | True |
| missing_disarmed_samples | 0 | 0 | True |
| post_touchdown_winding_current_a | 0 | 0 | True |
| post_touchdown_altitude_m | 0 | 1e-09 | True |
| post_touchdown_vertical_speed_m_s | 0 | 1e-09 | True |
| max_descent_speed_m_s | 0.0086931818 | 0.01 | True |
| final_height_m | 0 | 0.001 | True |
| final_vertical_speed_m_s | 0 | 0.01 | True |
| landing_horizontal_drift_m | 0.00089945042 | 0.02 | True |

Metrics: `{"duration_s": 252.0, "energy_wh": 13.715057615974713, "usable_remaining_wh": 57.32494238402529, "peak_battery_current_a": 20.46099504924987, "peak_rotor_speed_rpm": 6450.651822424, "contact_events": [{"time_s": 222.45268584096561, "vertical_speed_before_m_s": -0.0018802615043753451, "normal_impulse_n_s": 0.002704361319128016}], "leg_1_distance_m": 4.975877310022045, "leg_1_average_speed_m_s": 0.995175462004409, "leg_2_distance_m": 4.9758773148558495, "leg_2_average_speed_m_s": 0.9951754629711699, "left_yaw_deg": 89.99568918049695}`

## kf_minus_5pct: hover

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 8.0180289 | 71.04 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 13 | 13 | True |
| peak_shaft_torque_nm | 0.12082783 | 0.15 | True |
| peak_terminal_voltage_v | 7.8899946 | 11.1 | True |
| peak_rotor_thrust_n | 4.1673848 | 7.70085 | True |
| peak_battery_current_pack_a | 39.535662 | 200 | True |
| peak_battery_current_wiring_a | 39.535662 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0.1 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0 | 1.3962634 | True |
| hover_duration_shortfall_s | 0 | 0 | True |
| hover_height_error_m | 9.9175596e-08 | 0.02 | True |
| hover_horizontal_error_m | 0 | 0.02 | True |
| hover_speed_m_s | 1.3307913e-07 | 0.02 | True |

Metrics: `{"duration_s": 132.0, "energy_wh": 8.018028894822015, "usable_remaining_wh": 63.02197110517799, "peak_battery_current_a": 39.53566155533669, "peak_rotor_speed_rpm": 7025.204642553477, "contact_events": []}`

## kf_minus_5pct: circle

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 4.8592324 | 71.04 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 6.630415 | 13 | True |
| peak_shaft_torque_nm | 0.058761451 | 0.15 | True |
| peak_terminal_voltage_v | 7.0712615 | 11.1 | True |
| peak_rotor_thrust_n | 3.4022443 | 7.70085 | True |
| peak_battery_current_pack_a | 20.246642 | 200 | True |
| peak_battery_current_wiring_a | 20.246642 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0.021621565 | 1.3962634 | True |
| circle_duration_shortfall_s | 0 | 0 | True |
| circle_radius_error_m | 0.0027079837 | 0.05 | True |
| circle_altitude_error_m | 1.6286587e-06 | 0.02 | True |
| circle_speed_error_m_s | 0.00068607807 | 0.02 | True |

Metrics: `{"duration_s": 80.0, "energy_wh": 4.859232369462419, "usable_remaining_wh": 66.18076763053759, "peak_battery_current_a": 20.246641972335787, "peak_rotor_speed_rpm": 6347.605414574076, "contact_events": []}`

## kf_minus_5pct: maneuver

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 13.756918 | 71.04 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 6.6799401 | 13 | True |
| peak_shaft_torque_nm | 0.059244031 | 0.15 | True |
| peak_terminal_voltage_v | 7.2027763 | 11.1 | True |
| peak_rotor_thrust_n | 3.5220483 | 7.70085 | True |
| peak_battery_current_pack_a | 20.541805 | 200 | True |
| peak_battery_current_wiring_a | 20.541805 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0.14387872 | 1.3962634 | True |
| takeoff_horizontal_drift_m | 3.0007544e-16 | 0.02 | True |
| takeoff_height_error_m | 3.720834e-05 | 0.02 | True |
| leg_1_distance_error_m | 0.024415765 | 0.05 | True |
| leg_1_speed_error_m_s | 0.0048831531 | 0.02 | True |
| leg_1_height_error_m | 0.0020528583 | 0.02 | True |
| leg_1_cross_track_error_m | 8.8915803e-14 | 0.05 | True |
| leg_2_distance_error_m | 0.024415759 | 0.05 | True |
| leg_2_speed_error_m_s | 0.0048831519 | 0.02 | True |
| leg_2_height_error_m | 0.0020377163 | 0.02 | True |
| leg_2_cross_track_error_m | 1.3241816e-05 | 0.05 | True |
| hover_stop_speed_at_16.5_s | 0.0033048086 | 0.02 | True |
| hover_stop_speed_at_23_s | 4.1721274e-07 | 0.02 | True |
| hover_stop_speed_at_31.5_s | 0.0033047015 | 0.02 | True |
| left_yaw_error_deg | 0.0043174606 | 1 | True |
| early_contact_count | 0 | 0 | True |
| missing_touchdown | 0 | 0 | True |
| incoming_touchdown_speed_m_s | 0.0018802614 | 0.01 | True |
| landing_contact_count_error | 0 | 0 | True |
| missing_motor_cutoff | 0 | 0 | True |
| missing_disarmed_samples | 0 | 0 | True |
| post_touchdown_winding_current_a | 0 | 0 | True |
| post_touchdown_altitude_m | 0 | 1e-09 | True |
| post_touchdown_vertical_speed_m_s | 0 | 1e-09 | True |
| max_descent_speed_m_s | 0.0086931818 | 0.01 | True |
| final_height_m | 0 | 0.001 | True |
| final_vertical_speed_m_s | 0 | 0.01 | True |
| landing_horizontal_drift_m | 0.00091615024 | 0.02 | True |

Metrics: `{"duration_s": 252.0, "energy_wh": 13.756917840844972, "usable_remaining_wh": 57.283082159155036, "peak_battery_current_a": 20.54180468043983, "peak_rotor_speed_rpm": 6458.39839773381, "contact_events": [{"time_s": 222.45268584025607, "vertical_speed_before_m_s": -0.001880261432786475, "normal_impulse_n_s": 0.002575582110630914}], "leg_1_distance_m": 4.97558423457372, "leg_1_average_speed_m_s": 0.995116846914744, "leg_2_distance_m": 4.975584240706694, "leg_2_average_speed_m_s": 0.9951168481413388, "left_yaw_deg": 89.99568253943715}`

## voltage_10_5v: hover

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 7.5257443 | 67.2 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 13 | 13 | True |
| peak_shaft_torque_nm | 0.12082783 | 0.15 | True |
| peak_terminal_voltage_v | 7.8899947 | 10.5 | True |
| peak_rotor_thrust_n | 4.3867207 | 7.70085 | True |
| peak_battery_current_pack_a | 41.794842 | 200 | True |
| peak_battery_current_wiring_a | 41.794842 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0.2 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0 | 1.3962634 | True |
| hover_duration_shortfall_s | 0 | 0 | True |
| hover_height_error_m | 6.5322175e-09 | 0.02 | True |
| hover_horizontal_error_m | 0 | 0.02 | True |
| hover_speed_m_s | 9.3949371e-09 | 0.02 | True |

Metrics: `{"duration_s": 132.0, "energy_wh": 7.52574427864831, "usable_remaining_wh": 59.67425572135169, "peak_battery_current_a": 41.794842215641644, "peak_rotor_speed_rpm": 7025.2045238183055, "contact_events": []}`

## voltage_10_5v: circle

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 4.5605881 | 67.2 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 6.1716988 | 13 | True |
| peak_shaft_torque_nm | 0.054291637 | 0.15 | True |
| peak_terminal_voltage_v | 6.8410953 | 10.5 | True |
| peak_rotor_thrust_n | 3.3632167 | 7.70085 | True |
| peak_battery_current_pack_a | 19.557959 | 200 | True |
| peak_battery_current_wiring_a | 19.557959 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0.02206683 | 1.3962634 | True |
| circle_duration_shortfall_s | 0 | 0 | True |
| circle_radius_error_m | 0.0026921374 | 0.05 | True |
| circle_altitude_error_m | 1.1539532e-06 | 0.02 | True |
| circle_speed_error_m_s | 0.00068195143 | 0.02 | True |

Metrics: `{"duration_s": 80.0, "energy_wh": 4.560588076953966, "usable_remaining_wh": 62.63941192304604, "peak_battery_current_a": 19.557959454213613, "peak_rotor_speed_rpm": 6151.292892227402, "contact_events": []}`

## voltage_10_5v: maneuver

| Check | Measured | Limit | Pass |
|---|---:|---:|---|
| energy_wh | 12.929245 | 67.2 | True |
| decreasing_energy_wh | 0 | 0 | True |
| peak_winding_current_a | 6.3905702 | 13 | True |
| peak_shaft_torque_nm | 0.056424359 | 0.15 | True |
| peak_terminal_voltage_v | 7.0161776 | 10.5 | True |
| peak_rotor_thrust_n | 3.5296099 | 7.70085 | True |
| peak_battery_current_pack_a | 19.945686 | 200 | True |
| peak_battery_current_wiring_a | 19.945686 | 60 | True |
| longest_sampled_wiring_over_30A_s | 0 | 59.9 | True |
| ground_penetration_m | 0 | 0.001 | True |
| negative_rotor_speed_rad_s | 0 | 1e-08 | True |
| absolute_pitch_rad | 0.14326562 | 1.3962634 | True |
| takeoff_horizontal_drift_m | 2.8313796e-16 | 0.02 | True |
| takeoff_height_error_m | 3.9924078e-05 | 0.02 | True |
| leg_1_distance_error_m | 0.024120481 | 0.05 | True |
| leg_1_speed_error_m_s | 0.0048240962 | 0.02 | True |
| leg_1_height_error_m | 0.0020322782 | 0.02 | True |
| leg_1_cross_track_error_m | 2.123152e-13 | 0.05 | True |
| leg_2_distance_error_m | 0.024120497 | 0.05 | True |
| leg_2_speed_error_m_s | 0.0048240994 | 0.02 | True |
| leg_2_height_error_m | 0.0020180916 | 0.02 | True |
| leg_2_cross_track_error_m | 1.3814584e-05 | 0.05 | True |
| hover_stop_speed_at_16.5_s | 0.0034731304 | 0.02 | True |
| hover_stop_speed_at_23_s | 4.238647e-07 | 0.02 | True |
| hover_stop_speed_at_31.5_s | 0.0034732685 | 0.02 | True |
| left_yaw_error_deg | 0.0041569798 | 1 | True |
| early_contact_count | 0 | 0 | True |
| missing_touchdown | 0 | 0 | True |
| incoming_touchdown_speed_m_s | 0.0018802615 | 0.01 | True |
| landing_contact_count_error | 0 | 0 | True |
| missing_motor_cutoff | 0 | 0 | True |
| missing_disarmed_samples | 0 | 0 | True |
| post_touchdown_winding_current_a | 0 | 0 | True |
| post_touchdown_altitude_m | 0 | 1e-09 | True |
| post_touchdown_vertical_speed_m_s | 0 | 1e-09 | True |
| max_descent_speed_m_s | 0.0086931818 | 0.01 | True |
| final_height_m | 0 | 0.001 | True |
| final_vertical_speed_m_s | 0 | 0.01 | True |
| landing_horizontal_drift_m | 0.00089949508 | 0.02 | True |

Metrics: `{"duration_s": 252.0, "energy_wh": 12.929244748443198, "usable_remaining_wh": 54.27075525155681, "peak_battery_current_a": 19.945685613905162, "peak_rotor_speed_rpm": 6301.621744875434, "contact_events": [{"time_s": 222.4526858300145, "vertical_speed_before_m_s": -0.0018802614775584835, "normal_impulse_n_s": 0.002575582171959611}], "leg_1_distance_m": 4.975879518835073, "leg_1_average_speed_m_s": 0.9951759037670145, "leg_2_distance_m": 4.975879503091902, "leg_2_average_speed_m_s": 0.9951759006183805, "left_yaw_deg": 89.99584302018371}`
