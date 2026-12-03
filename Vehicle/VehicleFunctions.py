"""The electrical car: motors, inverters, battery, BMS, brakes and the longitudinal chassis, wired together."""
import numbers


class VehicleConfig:
    """Four-corner electrical drive train on the longitudinal chassis.

    Models: one motor and one inverter per corner sharing the battery, the BMS opening the contactors on a
        latched fault, hydraulic brakes blended with regen, and the chassis with wheel slip. Optionally the
        stand-in VCU turns a pedal into current requests.
    Not modeled: per-corner chassis (the chassis gets the average of the four motor torques and one motor speed,
        so different corner commands make no yaw), gearbox losses, power limiting and traction control (those
        are the real VCU firmware's).

    One control period (control_period_s, the inverters' 26 kHz current loop):
        pedal -> vcu (its own 10 ms loop, holding the request in between) or an external current/torque request
        -> each motor runs on the phase voltages its inverter set last period
        -> each inverter samples that period's currents, turns its motor's power into dc current and sets the
           voltages for the next period, so a request reaches the motor one period later, like the real VESC
        -> battery takes every inverter's dc current -> bms reads the pack (every 50 ms)
        -> brakes, blended with regen -> chassis. The wheels' speed sets the motors' speed for the next period

    Parameters:
        mass_without_battery_kg     everything but the battery; the battery's own mass is added (mass_kg)
        gear_ratio                  motor turns per wheel turn: wheel torque = motor torque * gear_ratio
        battery, bms, brake, chassis, tire   the parts
        motors, inverters           one each per corner, FL, FR, RL, RR. Independent instances
        vcu                         the stand-in VCU, or None when commands always come from outside
    Derived once from the parameters:
        motor_count, wheel_count, control_period_s
        mass_kg                     mass_without_battery_kg + the battery's mass. TODO: the driver isn't in here
        driveline_inertia_kgm2      the motors' rotors seen at each wheel: they spin gear_ratio times faster,
                                    so each adds J * gear_ratio^2
    State (end of the last step):
        current_commands_A          what each inverter was told in the last period (A peak, per corner)
    motor_speed_radps() works out the motors' speed from the chassis each time it's called
    Each part's own outputs describe its last step, which is the last control period: read motor.torque_Nm,
    inverter.dc_current_A, battery.terminal_voltage_V, chassis.speed_mps and so on from the parts.
    The 80 kW rule isn't enforced here; the bms only flags overpower.
    """

    def __init__(self, *, mass_without_battery_kg, gear_ratio, battery, bms, brake, chassis, tire, motors, inverters,
                 vcu=None):
        motors, inverters = list(motors), list(inverters)

        self.mass_without_battery_kg = mass_without_battery_kg
        self.gear_ratio = gear_ratio
        self.battery = battery
        self.bms = bms
        self.brake = brake
        self.chassis = chassis
        self.tire = tire
        self.motors = motors
        self.inverters = inverters
        self.vcu = vcu
        self.motor_count = len(motors)
        self.wheel_count = 2 * chassis.wheels_per_axle
        self.control_period_s = inverters[0].control_period_s
        self.mass_kg = mass_without_battery_kg + battery.mass_kg
        self.driveline_inertia_kgm2 = (sum(motor.rotor_inertia_kgm2 for motor in motors) * gear_ratio ** 2
                                       / self.wheel_count)
        self.reset()

    # puts the motors, inverters and battery back to their starting state and clears the commands.
    # the brake, bms, chassis and vcu get their own reset() in their migration steps (docs/conventions.md)
    def reset(self):
        for motor in self.motors:
            motor.reset()
        for inverter in self.inverters:
            inverter.reset()
        self.battery.reset()
        self.current_commands_A = [0.0] * self.motor_count

    def step(self, *, dt_s, apps_percent=0.0, bps_percent=0.0, steering_angle_rad=0.0, current_request_A=None,
             torque_request_Nm=None):
        """Advance dt_s, a whole number of control periods (one 10 ms VCU loop is 260 of them).

        Every input is held for the whole step.
        apps_percent: accelerator pedal, read by the stand-in vcu. Ignored when a request is given.
        bps_percent: brake pedal. steering_angle_rad: front steer (the chassis's experimental lateral model).
        current_request_A or torque_request_Nm (if both, the current is used) skip the stand-in vcu, for when
            something else decides, e.g. the real VCU firmware in a SIL test. A number goes to every corner;
            a sequence gives one per corner, FL, FR, RL, RR.
            current_request_A: what each inverter is told (A peak, like a VESC's set-current), see Inverter.
            torque_request_Nm: motor-shaft torque, turned into current at id = 0 (a convenience: field weakening
                changes the torque that current makes).
        """
        periods = round(dt_s / self.control_period_s)
        currents_A = self._one_value_per_corner(current_request_A) if current_request_A is not None else None
        torques_Nm = self._one_value_per_corner(torque_request_Nm) if torque_request_Nm is not None else None

        for _ in range(periods):
            self._step_period(apps_percent, bps_percent, steering_angle_rad, currents_A, torques_Nm)

    # motors turn gear_ratio times faster than the wheels (which can slip, so not the car's speed).
    # every motor spins at the front and rear wheels' average for now. TODO: each motor at its own wheel's speed
    def motor_speed_radps(self):
        return self.chassis.getWheelSpeed_radps(self.tire.radius_m) * self.gear_ratio

    def _step_period(self, apps_percent, bps_percent, steering_angle_rad, currents_A, torques_Nm):
        period_s = self.control_period_s
        if currents_A is None and torques_Nm is None:
            currents_A = [self.vcu.update(apps_percent, period_s)] * self.motor_count
        motor_speed_radps = self.motor_speed_radps()

        # a bms shutdown from an earlier period keeps the contactors open: no dc bus, so the inverters stop
        # switching and the motors just spin with the car
        contactors_closed = not self.bms.isShutdown()
        bus_voltage_V = self.battery.terminal_voltage_V if contactors_closed else 0.0
        for i, (motor, inverter) in enumerate(zip(self.motors, self.inverters)):
            request_A = currents_A[i] if currents_A is not None else motor.q_current_for_torque_A(torques_Nm[i])
            self.current_commands_A[i] = request_A
            motor.step(phase_voltages_V=inverter.phase_voltages_V if contactors_closed else None,
                       speed_radps=motor_speed_radps, dt_s=period_s)
            inverter.step(current_request_A=request_A,
                          d_current_A=motor.average_d_current_A, q_current_A=motor.average_q_current_A,
                          electrical_speed_radps=motor.electrical_speed_radps(),
                          electrical_angle_rad=motor.electrical_angle_rad(),
                          motor_power_W=motor.electrical_power_W, bus_voltage_V=bus_voltage_V, dt_s=period_s)
        self.battery.update(sum(inverter.dc_current_A for inverter in self.inverters), period_s)

        # bms reads the pack once per its own sample period (50 ms): voltage/temperature faults latch a shutdown,
        # overpower is only flagged
        self.bms.updateFromPack(self.battery, period_s)

        # negative motor torque is regen braking: the friction brakes only make up the rest of the pedal
        wheel_torque_Nm = self._wheel_torque_Nm()
        self.brake.update(bps_percent, regen_torque_Nm=max(0.0, -wheel_torque_Nm))
        self.chassis.update(wheel_torque_Nm, self.brake.getFrontWheelTorque_Nm(), self.brake.getRearWheelTorque_Nm(),
                            self.driveline_inertia_kgm2, self.mass_kg, self.tire, period_s,
                            steering_angle_rad=steering_angle_rad)

    # motor torque through the gearbox, per wheel, shared out evenly (4 hub motors: one each).
    # the chassis gives every wheel the same torque, so the motors' torques are averaged.
    # TODO: each wheel gets its own motor's torque once the chassis has a wheel per corner (torque vectoring)
    # TODO: gearbox losses
    def _wheel_torque_Nm(self):
        return sum(motor.torque_Nm for motor in self.motors) * self.gear_ratio / self.wheel_count

    def _one_value_per_corner(self, value):
        return [float(value)] * self.motor_count if isinstance(value, numbers.Real) else list(value)
