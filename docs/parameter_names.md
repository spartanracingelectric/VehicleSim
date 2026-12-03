# Parameter names

Every name each part takes (constructor parameters), keeps (state, outputs, derived values) or is stepped with
(`step()`, `reset()` and function arguments), with its value in the SR18 configs. Fill in **New name** for any
you want changed; leave it empty to keep the name.

Generated from the code on 2026-12-02, so it matches what is there now. "Meaning" is filled in where the code
documents the name; an empty Meaning means the code doesn't say yet. Parts still in the old style (camelCase,
`update()`) are listed too, with their current names.

Kinds: **parameter** = given to the constructor and not changed afterwards; **state / output / derived** = kept
by the part and updated as it runs (or worked out once from the parameters); **class-level** = defined on the
class: a constant, or (in the older tire models) the value from the last force calculation.

# The electrical car (`create_sr18()`)

## Car

`VehicleConfig` in `Vehicle/VehicleFunctions.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `gear_ratio` | parameter | 11.81 | motor turns per wheel turn: wheel torque = motor torque * gear_ratio | |
| `battery` | parameter | (TractiveBatteryPack) | the battery pack (shared by all four inverters) | |
| `bms` | parameter | (BMSConfig) | the battery management system | |
| `brake` | parameter | (BrakeConfig) | the hydraulic friction brakes | |
| `chassis` | parameter | (Chassis) | the four-wheel chassis; holds the car's mass, geometry and tire | |
| `driver` | parameter | (DriverConfig) | the driver (their mass is part of the chassis mass) | |
| `motors` | parameter | [(Motor), (Motor), (Motor), (Motor)] | one each per corner, FL, FR, RL, RR (the chassis's wheel order). | |
| `inverters` | parameter | [(Inverter), (Inverter), (Inverter), (Inverter)] | one each per corner, FL, FR, RL, RR (the chassis's wheel order). | |
| `vcu` | parameter | (VCUConfig) | the stand-in VCU, or None when commands always come from outside | |
| `motor_count` | state / output / derived | 4 | number of motor + inverter pairs (one per corner) | |
| `control_period_s` | state / output / derived | 3.84615e-05 | one inverter current-control period, the car's smallest step (1 / 26 kHz) | |
| `current_commands_A` | state / output / derived | [0, 0, 0, 0] | what each inverter was told in the last period (A peak, per corner) | |

## Car: step()

`VehicleConfig.step` in `Vehicle/VehicleFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `dt_s` | required | |
| `apps_percent` | 0 | |
| `bps_percent` | 0 | |
| `steering_angle_rad` | 0 | |
| `current_request_A` | None | |
| `torque_request_Nm` | None | |

## Car: reset()

`VehicleConfig.reset` in `Vehicle/VehicleFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `speed_mps` | 0 | |

## Motor (one per corner)

`Motor` in `Vehicle/Motor/motorFunctions.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `phase_resistance_ohm` | parameter | 0.0675 | stator resistance per phase | |
| `d_inductance_H` | parameter | 0.00012 | rotor-frame inductances | |
| `q_inductance_H` | parameter | 0.00024 | rotor-frame inductances | |
| `flux_linkage_Wb` | parameter | 0.0293 | permanent-magnet flux linkage | |
| `pole_count` | parameter | 10 | poles, not pole pairs | |
| `rotor_inertia_kgm2` | parameter | 0.000274 | inertia of the motor's rotor | |
| `peak_torque_Nm` | parameter | 21 | datasheet maximum shaft torque, before any gearbox | |
| `torque_constant_Nm_per_Arms` | parameter | 0.26 | datasheet Kt, for reference only (the model uses flux_linkage_Wb) | |
| `max_current_Arms` | parameter | 105 | datasheet maximum current, for reference (None = not given) | |
| `max_speed_rpm` | parameter | 20000 | datasheet speed limit, for reference (None = not given) | |
| `field_weakening_current_Arms` | parameter | 35 | how far the d current may go negative for field weakening | |
| `thermal_resistance_KpW` | parameter | — | windings to coolant, K/W; kept on motor.thermal (SR18: 0.175) | |
| `heat_capacity_JpK` | parameter | — | energy to heat the windings 1 K, J/K; kept on motor.thermal (SR18: 400, placeholder) | |
| `coolant_temp_C` | parameter | — | coolant into the motor; kept on motor.thermal (SR18: 25) | |
| `max_substep_s` | parameter | 5e-06 | longest internal electrical step; step() splits dt_s into equal substeps no longer than this | |
| `pole_pairs` | state / output / derived | 5 | pole_count / 2 | |
| `max_current_A` | state / output / derived | 148.492 | max_current_Arms as a peak value (x sqrt 2) | |
| `field_weakening_current_A` | state / output / derived | 49.4975 | field_weakening_current_Arms as a peak value | |
| `d_current_A` | state / output / derived | 0 | d-axis current at the end of the step (state) | |
| `q_current_A` | state / output / derived | 0 | q-axis current at the end of the step (state); makes the torque | |
| `speed_radps` | state / output / derived | 0 | mechanical rotor speed | |
| `angle_rad` | state / output / derived | 0 | mechanical rotor angle, 0 to 2 pi | |
| `torque_Nm` | state / output / derived | 0 | electromagnetic torque | |
| `electrical_power_W` | state / output / derived | 0 | power into the terminals = shaft power + copper loss | |
| `copper_loss_W` | state / output / derived | 0 | heat in the windings, average over the step | |
| `average_d_current_A` | state / output / derived | 0 | what the inverter's oversampled current sensors read | |
| `average_q_current_A` | state / output / derived | 0 | what the inverter's oversampled current sensors read | |
| `average_d_voltage_V` | state / output / derived | 0 | rotor-frame terminal voltage | |
| `average_q_voltage_V` | state / output / derived | 0 | rotor-frame terminal voltage | |

## Motor: step()

`Motor.step` in `Vehicle/Motor/motorFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `phase_voltages_V` | required | |
| `dt_s` | required | |
| `speed_radps` | None | |
| `load_torque_Nm` | 0 | |
| `damping_Nm_per_radps` | 0 | |
| `friction_torque_Nm` | 0 | |

## Motor: reset()

`Motor.reset` in `Vehicle/Motor/motorFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `speed_radps` | 0 | |
| `angle_rad` | 0 | |
| `winding_temp_C` | None | |

## Motor winding temperature

`WindingThermal` in `Vehicle/Motor/motorFunctions.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `thermal_resistance_KpW` | parameter | 0.175 | windings to coolant (K/W), sets where it settles. None = not modeled | |
| `heat_capacity_JpK` | parameter | 400 | energy to heat the windings by 1 K (J/K), sets how fast. None = not modeled | |
| `coolant_temp_C` | parameter | 25 | coolant going into the motor, fixed | |
| `is_modeled` | state / output / derived | True | True when both thermal values are given | |
| `time_constant_s` | state / output / derived | 70 | thermal_resistance * heat_capacity: time to 63% of a temperature change | |
| `temp_C` | state / output / derived | 25 | average winding temperature. Stays at its reset value when not modeled | |

## Inverter (one per corner)

`Inverter` in `Vehicle/Inverter/inverterFunctions.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `efficiency` | parameter | 0.97 | ac to dc, constant, both directions (PLACEHOLDER in the SR config) | |
| `max_abs_current_A` | parameter | 180 | l_abs_current_max, the firmware faults above this (fault not modeled) | |
| `max_dc_voltage_V` | parameter | 590 | l_max_vin | |
| `current_max_A` | parameter | 148.5 | l_current_max / l_current_min, motor current (min is braking, negative) | |
| `current_min_A` | parameter | -148.5 | l_current_max / l_current_min, motor current (min is braking, negative) | |
| `in_current_max_A` | parameter | 60 | l_in_current_max / l_in_current_min, battery current | |
| `in_current_min_A` | parameter | -60 | l_in_current_max / l_in_current_min, battery current | |
| `current_kp_V_per_A` | parameter | 0.18 | foc_current_kp / foc_current_ki, one PI for both axes | |
| `current_ki_V_per_As` | parameter | 67.5 | foc_current_kp / foc_current_ki, one PI for both axes | |
| `zero_vector_frequency_Hz` | parameter | 26000 | foc_f_zv. center-aligned pwm switches at half of this | |
| `samples_in_both_zero_vectors` | parameter | True | foc_sample_v0_v7: runs the current loop twice per switching period | |
| `max_duty` | parameter | 0.95 | l_max_duty, margin under the voltage limit | |
| `vd_max_fraction` | parameter | 0.98 | foc_mag_vd_max, how much of the voltage limit the d axis may take | |
| `decoupling` | parameter | 'cross_bemf' | foc_cc_decoupling, one of DECOUPLING_MODES | |
| `max_erpm` | parameter | 100000 | l_max_erpm / l_erpm_start: the driving current limit fades to 0 | |
| `erpm_start_fraction` | parameter | 0.8 | l_max_erpm / l_erpm_start: the driving current limit fades to 0 | |
| `field_weakening_current_max_A` | parameter | 49.5 | foc_fw_current_max (0 = field weakening off) | |
| `field_weakening_duty_start` | parameter | 0.8 | foc_fw_duty_start, as a fraction of max_duty | |
| `field_weakening_q_current_factor` | parameter | 0.05 | foc_fw_q_current_factor | |
| `motor_d_inductance_H` | parameter | 0.00012 | the inverter's copy of the motor's d inductance (for decoupling) | |
| `motor_q_inductance_H` | parameter | 0.00024 | the inverter's copy of the motor's q inductance (for decoupling) | |
| `motor_flux_linkage_Wb` | parameter | 0.0293 | the inverter's copy of the motor's flux linkage (back-emf feedforward) | |
| `motor_pole_count` | parameter | 10 | the inverter's copy of the motor's pole count (torque_command_Nm) | |
| `switching_frequency_Hz` | state / output / derived | 13000 | pwm switching frequency (half the zero-vector frequency) | |
| `switching_period_s` | state / output / derived | 7.69231e-05 | 1 / switching_frequency_Hz | |
| `control_frequency_Hz` | state / output / derived | 26000 | current-loop rate (26 kHz) | |
| `control_period_s` | state / output / derived | 3.84615e-05 | 1 / control_frequency_Hz, the period step() expects | |
| `is_switching` | state / output / derived | False | False until the first step with a dc bus, and while there's none | |
| `phase_voltages_V` | state / output / derived | None | the three leg voltages held for the next period, None when not switching | |
| `duty_cycles` | state / output / derived | [0, 0, 0] | per leg, 0 to 1 | |
| `is_voltage_saturated` | state / output / derived | False | the controller asked for more voltage than the bus can make | |
| `d_current_target_A` | state / output / derived | 0 | after field weakening and the limits | |
| `q_current_target_A` | state / output / derived | 0 | after field weakening and the limits | |
| `torque_command_Nm` | state / output / derived | 0 | the torque the current target makes (nan without the motor values). | |
| `ac_power_W` | state / output / derived | 0 | positive = power out of the battery | |
| `dc_power_W` | state / output / derived | 0 | positive = power out of the battery | |
| `dc_current_A` | state / output / derived | 0 | positive = power out of the battery | |
| `loss_W` | state / output / derived | 0 | positive = power out of the battery | |
| `gate_states` | state / output / derived | [0, 0, 0] | pwm only: each leg's upper switch on (1) or off (0) | |
| `lower_gate_states` | state / output / derived | [1, 1, 1] | pwm only: each leg's lower switch, the opposite of gate_states | |
| `switched_voltages_V` | state / output / derived | [0, 0, 0] | pwm only: each leg's instantaneous voltage (0 or the bus) | |
| `switched_dc_current_A` | state / output / derived | 0 | pwm only: battery current at this instant | |

## Inverter: step()

`Inverter.step` in `Vehicle/Inverter/inverterFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `current_request_A` | required | |
| `d_current_A` | required | |
| `q_current_A` | required | |
| `electrical_speed_radps` | required | |
| `electrical_angle_rad` | required | |
| `motor_power_W` | required | |
| `bus_voltage_V` | required | |
| `dt_s` | required | |

## Inverter: modulate()

`Inverter.modulate` in `Vehicle/Inverter/inverterFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `d_voltage_V` | required | |
| `q_voltage_V` | required | |
| `electrical_angle_rad` | required | |
| `bus_voltage_V` | required | |

## Inverter: switch()

`Inverter.switch` in `Vehicle/Inverter/inverterFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `time_s` | required | |
| `bus_voltage_V` | required | |
| `phase_currents_A` | None | |

## Battery pack

`TractiveBatteryPack` in `Vehicle/Battery/TractiveBatteryPack.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `mass_kg` | parameter | 63.5029 | pack mass | |
| `cell` | parameter | (Cell) | the cell model every cell in the pack uses | |
| `series_cells` | parameter | 140 | cells in series (sets the voltage) | |
| `parallel_cells` | parameter | 3 | cells in parallel per series group (sets the capacity) | |
| `specific_heat_jpkgk` | parameter | 900 | energy to heat 1 kg of pack by 1 K, J/(kg K) | |
| `thermal_resistance_kpw` | parameter | None | pack to ambient, K/W (None = no cooling) | |
| `num_modules` | parameter | 10 | number of modules (for the BMS readings) | |
| `cells_per_module` | parameter | 14 | series cells per module | |
| `thermistors_per_module` | parameter | 10 | temperature sensors per module | |
| `cell_voltage_offsets_mV` | parameter | [140 values] | a fake error added to each cell-voltage reading | |
| `temperature_offsets_C` | parameter | [100 values] | a fake error added to each thermistor reading | |
| `hv_sense_offset_V` | parameter | 0 | a fake error added to the pack-voltage reading | |
| `initial_soc` | parameter | 1 | state of charge reset() starts from, 0 to 1 | |
| `initial_temp_C` | parameter | 25 | pack temperature reset() starts from | |
| `ambient_temp_C` | parameter | 25 | air temperature the pack cools towards | |
| `cell_capacity_ah` | state / output / derived | 5 | copy of cell.capacity_ah (older code) | |
| `cell_nominal_voltage_v` | state / output / derived | 3.6 | copy of cell.nominal_voltage_v (older code) | |
| `cell_internal_resistance_ohm` | state / output / derived | 0.0067 | copy of cell.internal_resistance_ohm (older code) | |
| `cell_max_discharge_current_a` | state / output / derived | 125 | copy of cell.max_discharge_current_a (older code) | |
| `ocv_soc` | state / output / derived | [90 values] | copy of the cell's open-circuit-voltage table, SOC points | |
| `ocv_cell_voltage_v` | state / output / derived | [90 values] | copy of the cell's open-circuit-voltage table, voltages | |
| `total_cells` | state / output / derived | 420 | series_cells * parallel_cells | |
| `capacity_ah` | state / output / derived | 15 | pack capacity, Ah | |
| `nominal_voltage_v` | state / output / derived | 504 | pack nominal voltage | |
| `nominal_energy_kwh` | state / output / derived | 7.56 | pack nominal energy | |
| `internal_resistance_ohm` | state / output / derived | 0.312667 | whole-pack internal resistance | |
| `max_discharge_current_a` | state / output / derived | 375 | rated max pack current | |
| `heat_capacity_jpk` | state / output / derived | 57152.6 | mass * specific heat: energy to heat the pack 1 K | |
| `min_voltage_v` | state / output / derived | 398.09 | pack voltage when empty | |
| `max_voltage_v` | state / output / derived | 570.29 | pack voltage when full | |
| `save_history` | state / output / derived | True | keep every step in the *_history lists | |
| `soc` | state / output / derived | 1 | state of charge, 0 (empty) to 1 (full) | |
| `temp_C` | state / output / derived | 25 | pack temperature | |
| `elapsed_time_s` | state / output / derived | 0 | time stepped since reset | |
| `current_A` | state / output / derived | 0 | pack current, positive = discharging | |
| `open_circuit_voltage_V` | state / output / derived | 570.29 | pack voltage with no current | |
| `terminal_voltage_V` | state / output / derived | 570.29 | pack voltage at its terminals, with this current (the dc bus) | |
| `terminal_power_W` | state / output / derived | 0 | terminal voltage * current | |
| `heat_W` | state / output / derived | 0 | heat from the internal resistance | |
| `discharged_energy_kWh` | state / output / derived | 0 | energy taken out since reset | |
| `charged_energy_kWh` | state / output / derived | 0 | energy put back (regen) since reset | |
| `shunt_coulomb_count_C` | state / output / derived | 0 | charge through the current sensor since reset | |
| `time_s` | state / output / derived | [0] | history: time of each step | |
| `soc_history` | state / output / derived | [1] | history: SOC at each step | |
| `temp_history_C` | state / output / derived | [25] | history: temperature at each step | |
| `current_history_A` | state / output / derived | [0] | history: current at each step | |
| `voltage_history_V` | state / output / derived | [570.29] | history: terminal voltage at each step | |
| `power_history_W` | state / output / derived | [0] | history: terminal power at each step | |

## Battery cell

`Cell` in `Vehicle/Battery/Cell.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `capacity_ah` | parameter | 5 | cell capacity, Ah | |
| `nominal_voltage_v` | parameter | 3.6 | cell nominal voltage | |
| `internal_resistance_ohm` | parameter | 0.0067 | cell internal resistance | |
| `max_discharge_current_a` | parameter | 125 | rated max cell current | |
| `ocv_soc` | parameter | [90 values] | open-circuit-voltage table: SOC points | |
| `ocv_voltage_v` | parameter | [90 values] | open-circuit-voltage table: voltage at each SOC point | |
| `min_voltage_v` | state / output / derived | 2.8435 | cell voltage when empty (first table point) | |
| `max_voltage_v` | state / output / derived | 4.0735 | cell voltage when full (last table point) | |

## BMS

`BMSConfig` in `Vehicle/BMS/BMSConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `max_cell_voltage_threshold_mV` | parameter | 4200 | over-voltage fault above this cell voltage | |
| `min_cell_voltage_threshold_mV` | parameter | 2800 | under-voltage fault below this cell voltage | |
| `max_temp_threshold_C` | parameter | 60 | over-temperature fault above this | |
| `min_temp_threshold_C` | parameter | 0 | under-temperature fault below this | |
| `max_power_threshold_kW` | parameter | 80 | overpower flag above this (80 kW rule; only flagged) | |
| `sample_period_s` | parameter | 0.05 | how often the bms reads the pack | |
| `time_to_next_sample_s` | state / output / derived | 0 | reads on the first update | |
| `cell_voltages_mV` | state / output / derived | [] | last sampled cell voltages | |
| `temperatures_C` | state / output / derived | [] | last sampled thermistor temperatures | |
| `power_kW` | state / output / derived | 0 | pack power from the last sample | |
| `current_mA` | state / output / derived | 0 | pack current from the last sample | |
| `max_voltage_mV` | state / output / derived | 0 | highest cell voltage in the last sample | |
| `min_voltage_mV` | state / output / derived | 0 | lowest cell voltage in the last sample | |
| `average_voltage_mV` | state / output / derived | 0 | average cell voltage in the last sample | |
| `total_voltage_mV` | state / output / derived | 0 | sum of the cell voltages in the last sample | |
| `max_temperature_C` | state / output / derived | 0 | hottest thermistor in the last sample | |
| `min_temperature_C` | state / output / derived | 0 | coldest thermistor in the last sample | |
| `average_temperature_C` | state / output / derived | 0 | average thermistor in the last sample | |
| `shutdown` | state / output / derived | False | latched fault: contactors open until reset | |

## Brakes

`BrakeConfig` in `Vehicle/Brake/BrakeConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `mass_kg` | parameter | 10 | brake system mass (placeholder, unused) | |
| `max_pedal_force_N` | parameter | 500 | what the driver pushes with at 100% pedal | |
| `pedal_ratio` | parameter | 5 | push rod force / pedal force | |
| `front_bias` | parameter | 0.65 | balance bar: fraction of the push rod force going to the front | |
| `front_master_cylinder_bore_m` | parameter | — | front master cylinder diameter (only its area is kept) | |
| `rear_master_cylinder_bore_m` | parameter | — | rear master cylinder diameter (only its area is kept) | |
| `front_caliper_piston_diameter_m` | parameter | — | front caliper piston diameter (only the total area is kept) | |
| `front_caliper_pistons_per_side` | parameter | — | front caliper pistons per side of the rotor (only the total area is kept) | |
| `rear_caliper_piston_diameter_m` | parameter | — | rear caliper piston diameter (only the total area is kept) | |
| `rear_caliper_pistons_per_side` | parameter | — | rear caliper pistons per side of the rotor (only the total area is kept) | |
| `pad_mu` | parameter | 0.45 | pad on rotor friction | |
| `front_rotor_radius_m` | parameter | 0.085 | effective radius, middle of the pad | |
| `rear_rotor_radius_m` | parameter | 0.08 | effective rear rotor radius (middle of the pad) | |
| `front_master_cylinder_area_m2` | state / output / derived | 0.000197933 | derived: front master cylinder area | |
| `rear_master_cylinder_area_m2` | state / output / derived | 0.000197933 | derived: rear master cylinder area | |
| `front_piston_area_m2` | state / output / derived | 0.000981748 | derived: total front piston area on one side | |
| `rear_piston_area_m2` | state / output / derived | 0.000380133 | derived: total rear piston area on one side | |
| `bps_percent` | state / output / derived | 0 | brake pedal, 0 to 100 | |
| `regen_torques_Nm` | state / output / derived | [0, 0, 0, 0] | braking torque each wheel's motor already provides, FL, FR, RL, RR | |
| `front_pressure_Pa` | state / output / derived | 0 | front line pressure (the pressure sensor) | |
| `rear_pressure_Pa` | state / output / derived | 0 | rear line pressure (the pressure sensor) | |

## VCU stand-in

`VCUConfig` in `Vehicle/VCU/VCUConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `loop_period_s` | parameter | 0.01 | how often the VCU runs its loop | |
| `max_current_request_A` | parameter | 95.5631 | request per motor at 100% pedal | |
| `apps_percent` | state / output / derived | 0 | accelerator pedal read on the last loop, 0 to 100 | |
| `current_request_A` | state / output / derived | 0 | current request from the last loop, held in between (A peak) | |
| `time_to_next_loop_s` | state / output / derived | 0 | runs its first loop on the first update | |

## Driver

`DriverConfig` in `Vehicle/Driver/DriverConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `mass_kg` | parameter | 70 | driver mass with suit and helmet (PLACEHOLDER 70 kg) | |

## Chassis

`Chassis` in `Vehicle/Chassis/chassisFunctions.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `mass` | parameter | 337.603 | whole car mass, kg (battery included) | |
| `rear_weight_distribution` | parameter | 0.509 | share of the weight on the rear axle when parked, 0 to 1 | |
| `cg_height` | parameter | 0.312942 | height of the centre of gravity, m | |
| `wheelbase` | parameter | 1.53924 | front axle to rear axle, m | |
| `front_track` | parameter | 1.219 | distance between the two front wheels, m | |
| `rear_track` | parameter | 1.194 | distance between the two rear wheels, m | |
| `front_lateral_transfer` | parameter | 0.413 | front axle's share of the left/right load transfer in a corner, 0 to 1 | |
| `yaw_inertia` | parameter | 115 | resistance to turning about the vertical axis, kg m^2 | |
| `wheel_radius` | parameter | 0.2032 | rolling radius of the tire, m | |
| `wheel_inertia` | parameter | 0.225 | one wheel + tire + hub + brake rotor spinning, kg m^2 (the motor is driveline_inertia) | |
| `driveline_inertia` | parameter | 0.0382165 | a drive motor's rotor as felt at its wheel, kg m^2 (rotor inertia * gear ratio^2) | |
| `rolling_resistance` | parameter | 0.015 | rolling resistance force / normal load | |
| `min_slip_speed` | parameter | 1 | slip ratio divides by speed; below this speed it divides by this instead, m/s | |
| `tire` | parameter | (TireConfig) | the tire model used on all four wheels | |
| `aero` | parameter | (AeroConfig) | drag and downforce model | |
| `steering` | parameter | (SteeringConfig) | steering geometry (Ackermann) | |
| `speed_mps` | state / output / derived | 0 | body velocity, forward and to the left | |
| `lateral_speed_mps` | state / output / derived | 0 | body velocity, forward and to the left | |
| `yaw_rate_radps` | state / output / derived | 0 | turning rate, positive to the left | |
| `heading_rad` | state / output / derived | 0 | which way the car points (world frame) | |
| `x_m` | state / output / derived | 0 | position along the world x axis | |
| `y_m` | state / output / derived | 0 | position along the world y axis | |
| `distance_m` | state / output / derived | 0 | distance travelled since reset | |
| `wheel_speeds_radps` | state / output / derived | [0, 0, 0, 0] | four | |
| `x_acceleration_mps2` | state / output / derived | 0 | car's acceleration along x over the last step | |
| `y_acceleration_mps2` | state / output / derived | 0 | car's acceleration along y over the last step | |
| `tire_loads_N` | state / output / derived | [813.068, 813.068, 842.875, 842.875] | four each | |
| `longitudinal_x_forces_N` | state / output / derived | [0, 0, 0, 0] | four each | |
| `lateral_y_forces_N` | state / output / derived | [0, 0, 0, 0] | four each | |
| `slip_ratios` | state / output / derived | [0, 0, 0, 0] | four each | |
| `slip_angles_rad` | state / output / derived | [0, 0, 0, 0] | four each | |
| `steer_angles_rad` | state / output / derived | [0, 0, 0, 0] | four (the rears are 0) | |
| `is_traction_limited` | state / output / derived | False | a tire is at the top of its force curve (more torque just spins or locks | |

## Chassis: step()

`Chassis.step` in `Vehicle/Chassis/chassisFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `drive_torques_Nm` | required | |
| `brake_torques_Nm` | required | |
| `steering_angle_rad` | 0 | |
| `dt_s` | required | |

## Chassis: reset()

`Chassis.reset` in `Vehicle/Chassis/chassisFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `speed_mps` | 0 | |

## Tire (Dugoff, electrical car)

`TireConfig` in `Vehicle/Tire/TireConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `radius_m` | parameter | 0.2032 | radius of the tire in meters | |
| `longitudinal_stiffness` | parameter | None | fixed slip stiffness along the wheel, N per unit slip (None: use the per-load one) | |
| `lateral_stiffness` | parameter | None | fixed cornering stiffness, N/rad (None: use the per-load one) | |
| `tireroadfriction` | parameter | 1.5 | friction between tire and road, can be set later | |
| `longitudinal_stiffness_per_load` | parameter | 25.691 | longitudinal stiffness / Fz, stiffness grows with load | |
| `lateral_stiffness_per_load` | parameter | 33.959 | lateral stiffness / Fz, stiffness grows with load | |
| `force_filter_time_constant_s` | parameter | 0 | lag on the tire forces (relaxation), 0 = none | |
| `model_name` | class-level | 'dugoff' | which tire model this is, MagicFormulaTireConfig is "magic_formula" | |
| `GRIP_LIMIT_FRACTION` | class-level | 0.95 | at the grip limit once the tire makes this much of mu Fz | |
| `tireSlipRatio` | class-level | 0 | longitudinal slip ratio | |
| `tireSlipAngle` | class-level | 0 | lateral slip angle | |
| `tireDownForce` | class-level | 0 | downward force on the tire | |
| `tireLongitudinalForce` | class-level | 0 | longitudinal force on the tire | |
| `tireLateralForce` | class-level | 0 | lateral force on the tire | |
| `tireCouplingFactor` | class-level | 0 | last call: Dugoff lambda, how close the tire is to sliding (< 1 = sliding) | |

## Aero

`AeroConfig` in `Vehicle/Aero/AeroConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `lift_area_m2` | parameter | 0 | downforce coefficient * frontal area (Cl A) | |
| `drag_area_m2` | parameter | 1.2 | drag coefficient * frontal area (Cd A) | |
| `rear_downforce_fraction` | parameter | 0.5 | share of the downforce on the rear axle, 0 to 1 | |

## Steering

`SteeringConfig` in `Vehicle/Steering/SteeringConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `wheelbase_m` | parameter | 1.53924 | front axle to rear axle | |
| `track_m` | parameter | 1.219 | front track width (the steered axle) | |
| `ackerman_fraction` | parameter | 0.52 | 0 = parallel steer, 1 = full Ackermann | |
| `front_track_m` | parameter | 1.219 | same as track_m | |
| `rear_track_m` | parameter | 0 | rear track width (not used by the geometry) | |

# Chassis equations (shared by both cars)

## derivatives()

`derivatives` in `Vehicle/Chassis/chassisFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `state` | required | |
| `chassis` | required | |
| `steer_angles_rad` | required | |
| `wheel_torques_Nm` | required | |
| `x_acceleration_mps2` | required | |
| `y_acceleration_mps2` | required | |
| `external_yaw_moment_Nm` | 0 | |

## tire_loads_N()

`tire_loads_N` in `Vehicle/Chassis/chassisFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `chassis` | required | |
| `speed_mps` | required | |
| `x_acceleration_mps2` | required | |
| `y_acceleration_mps2` | required | |

## corner_slips()

`corner_slips` in `Vehicle/Chassis/chassisFunctions.py`

| Argument | Default | New name |
|---|---|---|
| `chassis` | required | |
| `speed_mps` | required | |
| `lateral_speed_mps` | required | |
| `yaw_rate_radps` | required | |
| `wheel_speeds_radps` | required | |
| `steer_angles_rad` | required | |

## derivatives(): the state list and the outputs

| Position / key | Meaning | New name |
|---|---|---|
| state[0] `x_m` | position along the world x axis | |
| state[1] `y_m` | position along the world y axis | |
| state[2] `heading_rad` | which way the car points | |
| state[3] `speed_mps` | velocity along the car (x) | |
| state[4] `lateral_speed_mps` | velocity across the car (y), positive to the left | |
| state[5] `yaw_rate_radps` | turning rate, positive to the left | |
| state[6:10] `wheel_speeds_radps` | FL, FR, RL, RR | |
| outputs `tire_loads_N` | normal load per tire | |
| outputs `longitudinal_x_forces_N` | tire force along the wheel | |
| outputs `lateral_y_forces_N` | tire force across the wheel | |
| outputs `slip_ratios` | per wheel | |
| outputs `slip_angles_rad` | per wheel | |
| outputs `at_grip_limit` | per wheel, at the top of the tire's force curve | |
| outputs `x_acceleration_mps2` | car's acceleration along x this step | |
| outputs `y_acceleration_mps2` | car's acceleration along y this step | |

# The skidpad car (`create_skidpad()`) and its controllers

## Skidpad car (also a Chassis; the runners keep their own state)

`Chassis` in `Vehicle/Chassis/chassisFunctions.py, numbers in Vehicle/VehicleConfigs/SR18_skidpad.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `mass` | parameter | 277.6 | whole car mass, kg (battery included) | |
| `rear_weight_distribution` | parameter | 0.477 | share of the weight on the rear axle when parked, 0 to 1 | |
| `cg_height` | parameter | 0.303 | height of the centre of gravity, m | |
| `wheelbase` | parameter | 1.53 | front axle to rear axle, m | |
| `front_track` | parameter | 1.219 | distance between the two front wheels, m | |
| `rear_track` | parameter | 1.194 | distance between the two rear wheels, m | |
| `front_lateral_transfer` | parameter | 0.413 | front axle's share of the left/right load transfer in a corner, 0 to 1 | |
| `yaw_inertia` | parameter | 115 | resistance to turning about the vertical axis, kg m^2 | |
| `wheel_radius` | parameter | 0.2032 | rolling radius of the tire, m | |
| `wheel_inertia` | parameter | 0.225 | one wheel + tire + hub + brake rotor spinning, kg m^2 (the motor is driveline_inertia) | |
| `driveline_inertia` | parameter | 0.0382165 | a drive motor's rotor as felt at its wheel, kg m^2 (rotor inertia * gear ratio^2) | |
| `rolling_resistance` | parameter | 0.015 | rolling resistance force / normal load | |
| `min_slip_speed` | parameter | 1 | slip ratio divides by speed; below this speed it divides by this instead, m/s | |
| `tire` | parameter | (PacejkaR20TireConfig) | the tire model used on all four wheels | |
| `aero` | parameter | (AeroConfig) | drag and downforce model | |
| `steering` | parameter | (SteeringConfig) | steering geometry (Ackermann) | |
| `speed_mps` | state / output / derived | 0 | body velocity, forward and to the left | |
| `lateral_speed_mps` | state / output / derived | 0 | body velocity, forward and to the left | |
| `yaw_rate_radps` | state / output / derived | 0 | turning rate, positive to the left | |
| `heading_rad` | state / output / derived | 0 | which way the car points (world frame) | |
| `x_m` | state / output / derived | 0 | position along the world x axis | |
| `y_m` | state / output / derived | 0 | position along the world y axis | |
| `distance_m` | state / output / derived | 0 | distance travelled since reset | |
| `wheel_speeds_radps` | state / output / derived | [0, 0, 0, 0] | four | |
| `x_acceleration_mps2` | state / output / derived | 0 | car's acceleration along x over the last step | |
| `y_acceleration_mps2` | state / output / derived | 0 | car's acceleration along y over the last step | |
| `tire_loads_N` | state / output / derived | [712.131, 712.131, 649.497, 649.497] | four each | |
| `longitudinal_x_forces_N` | state / output / derived | [0, 0, 0, 0] | four each | |
| `lateral_y_forces_N` | state / output / derived | [0, 0, 0, 0] | four each | |
| `slip_ratios` | state / output / derived | [0, 0, 0, 0] | four each | |
| `slip_angles_rad` | state / output / derived | [0, 0, 0, 0] | four each | |
| `steer_angles_rad` | state / output / derived | [0, 0, 0, 0] | four (the rears are 0) | |
| `is_traction_limited` | state / output / derived | False | a tire is at the top of its force curve (more torque just spins or locks | |

## Tire (Pacejka R20, skidpad car)

`PacejkaR20TireConfig` in `Vehicle/Tire/PacejkaR20TireConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `radius_m` | parameter | 0.2032 | rolling radius | |
| `psi` | parameter | 12 | tire pressure the fit is read at, 8 to 14 psi | |
| `track_grip_scale` | parameter | 0.6 | scales the peak force from the test rig down to a real track | |
| `long_params` | state / output / derived | [6 values] | fitted longitudinal coefficients (C, c1, c2, c3, c4, E) | |
| `lat_params` | state / output / derived | [6 values] | fitted lateral coefficients (C, c1, c2, c3, c4, E) | |
| `normalized_slip` | state / output / derived | 0 | last call: how far along the friction ellipse, 1 = at the limit | |
| `model_name` | class-level | 'pacejka_r20' | which tire model this is | |
| `LONG_PARAMS_BY_PSI` | class-level | {4 entries} | fitted longitudinal coefficients at 8, 10, 12 and 14 psi | |
| `LAT_PARAMS_BY_PSI` | class-level | {4 entries} | fitted lateral coefficients at 8, 10, 12 and 14 psi | |
| `PSI_MIN` | class-level | 8 | lowest tested pressure; lower psi is clamped to it | |
| `PSI_MAX` | class-level | 14 | highest tested pressure; higher psi is clamped to it | |
| `TRACK_GRIP_SCALE` | class-level | 0.65 | default track_grip_scale (from matching an endurance lap time) | |
| `X_PEAK_SEARCH_MAX` | class-level | 50 | how far the search for the force curve's peak looks (in B * slip) | |

## Torque limits (the skidpad runners' limits=)

`TorqueLimitConfig` in `Vehicle/Motor/TorqueLimitConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `rpm_points` | parameter | [0, 12000, 15000, 18617] | motor speed points of the torque curve | |
| `torque_points_Nm` | parameter | [21, 21, 16.8, 0] | max motor torque at each rpm point | |
| `gear_ratio` | parameter | 11.81 | motor turns per wheel turn | |
| `power_limit_W` | parameter | 80000 | total power cap (80 kW rule) | |
| `efficiency` | parameter | 1 | drivetrain efficiency used in the power cap (placeholder 1) | |

## Skidpad driver

`SkidPadDriverConfig` in `Vehicle/Driver/SkidPadDriverConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `mode` | parameter | 'circle' | 'fixed' = steering from delta_rad(t), 'circle' = pure pursuit | |
| `target_speed_mps` | parameter | (function) | target speed as a function of time | |
| `radius_m` | parameter | 9.125 | circle radius (circle mode) | |
| `turn` | parameter | 'left' | 'left' or 'right' | |
| `lookahead_m` | parameter | 3 | pure-pursuit lookahead distance | |
| `wheelbase_m` | parameter | 1.53 | wheelbase used by pure pursuit | |
| `speed_kp` | parameter | 30 | speed controller proportional gain | |
| `speed_ki` | parameter | 10 | speed controller integral gain | |
| `max_wheeltorque_Nm` | parameter | 248 | speed controller output limit, per wheel | |
| `delta_rad` | parameter | None | steering as a function of time (fixed mode) | |
| `center_m` | parameter | [0, 9.125] | circle centre (x, y) (circle mode) | |
| `speed_pi` | state / output / derived | (PIDController) | the speed PI controller | |

## Rear torque vectoring

`RearTVConfig` in `Vehicle/VCU/RearTVConfig.py`

| Name | Kind | SR18 value | Meaning | New name |
|---|---|---|---|---|
| `kp_Nm_per_radps` | parameter | 200 | torque cut per rad/s of yaw-rate error | |
| `ki_Nm_per_rad` | parameter | 0 | integral gain on the yaw-rate error | |
| `wheelbase_m` | parameter | 1.53924 | wheelbase in the yaw-rate reference | |
| `ref_filter_time_s` | parameter | 0.05 | time constant of the yaw-rate reference filter | |
| `understeer_gradient` | parameter | 0 | K_us in the reference (number or function of speed) | |
| `mode` | parameter | 'inside_cut' | 'inside_cut', 'oracle' or 'off' | |
| `torque_rate_limit_Nm_per_s` | parameter | None | how fast the cut may change, None = no limit | |
| `tv_pi` | state / output / derived | (PIDController) | the yaw-rate PI controller | |
| `r_ref_filtered_radps` | state / output / derived | None | filtered yaw-rate reference | |
| `previous_cut_Nm` | state / output / derived | 0 | last update's cut, for the rate limit | |
| `r_ref_radps` | state / output / derived | 0 | yaw-rate reference before filtering | |
| `yaw_error_radps` | state / output / derived | 0 | reference minus actual yaw rate (turn-signed) | |
| `inside_cut_Nm` | state / output / derived | 0 | torque taken off the inside rear wheel | |
| `is_saturated` | state / output / derived | False | the cut has reached the whole base torque | |
