import math
import numbers


class VehicleConfig:
    # num_motors: how many motor + inverter pairs share the battery (each motor has its own inverter)
    # gear_ratio: motor turns per wheel turn (wheel torque = motor torque * gear_ratio)
    def __init__(self, vehicle_mass_kg, axel, battery, bms, brake, chassis, driver, inverters, motors, tire,
                 vcu=None, num_motors=4, gear_ratio=1.0):
        self.vehicle_mass_kg = vehicle_mass_kg
        # self.axel = axel
        self.battery = battery
        self.bms = bms
        self.brake = brake
        self.chassis = chassis
        # self.driver = driver
        self.inverters = list(inverters)
        self.motors = list(motors) # gets 4 motors: front left, front right, rear left, rear right
        self.tire = tire
        self.vcu = vcu
        self.num_motors = num_motors
        
        if len(self.motors) != num_motors or len(self.inverters) != num_motors:
            raise ValueError(f"Need one motor and one inverter per motor: num_motors={num_motors}, "
                             f"got {len(self.motors)} motors and {len(self.inverters)} inverters")
        if len({id(m) for m in self.motors}) != num_motors or len({id(i) for i in self.inverters}) != num_motors:
            raise ValueError("Each corner needs independent motor and inverter instances")
        if len({i.control_period_s for i in self.inverters}) != 1:
            raise ValueError("All inverters must use the same control period")

        # temporary here because we're missing other models
        self.gear_ratio = gear_ratio

        # what this car told each inverter last period (A peak). everything else lives on the part that makes it:
        # motor.torque_Nm, motor.copper_loss_W, inverter.dc_current_A, inverter.torque_command_Nm,
        # vcu.current_request_A, battery.current_A, chassis.speed_mps
        # torque request / command / feedback line up with the log's MCM Torque Command / Commanded Torque / Torque Feedback
        self.last_current_request_A = [0.0] * self.num_motors

    # One update = one inverter current-control period:
    #   pedal -> vcu (runs its own 10 ms loop, holds the request in between)
    #   -> each motor runs on the phase voltages its inverter set last period (in small electrical steps)
    #   -> each inverter samples that period's currents, turns its motor's power into dc current, and works out
    #      the voltages for next period (VESC current limits, field weakening, current control), so a request
    #      reaches the motor one period later, like the real VESC
    #   -> battery takes every inverter's dc current -> bms reads the pack
    #   -> chassis: motor torque through the gearbox spins the wheels, the brakes (brake pedal, BPS %) hold them back,
    #      the tires push the car. the wheels' speed sets the motor speed for next time
    #
    # the 80 kW rule isn't enforced here, the flashed VCU has its own power limiting algorithm.
    # the bms just flags overpower so you can see when a request would break the rule
    #
    # Scalars broadcast to all motors; sequences use FL, FR, RL, RR order.
    # Current requests are A peak at the motor, not battery current or RMS.
    #
    # torque_request_Nm or current_request_A (per motor) skip the car's own vcu, for when something else decides,
    # e.g. the real VCU firmware in a SIL test (the stand-in VCU isn't updated):
    #   torque_request_Nm: converted to current at id=0 (convenience API)
    #   current_request_A: the inverters are told a current (A peak, like a VESC's set-current), see Inverter
    # (the motor's electrical substep is the motor's own max_substep_s)
    def update(self, apps_percent=0.0, torque_request_Nm=None, current_request_A=None, *, bps_percent=0.0,
               steering_angle_rad=0.0):
        control_period_s = self.getControlPeriod_s()
        if torque_request_Nm is not None and current_request_A is not None:
            raise ValueError("Set current_request_A or torque_request_Nm, not both")
        if torque_request_Nm is None and current_request_A is None:
            if self.vcu is None:
                raise ValueError("External current/torque commands are required without a stand-in VCU")
            current_request_A = self.vcu.update(apps_percent, control_period_s)
        currents = self._corner_requests(current_request_A) if current_request_A is not None else None
        torques = self._corner_requests(torque_request_Nm) if torque_request_Nm is not None else None
        motor_speed_radps = self.getMotorSpeed_radps()

        # a bms shutdown from an earlier period keeps the contactors open
        self.updateDrives(motor_speed_radps, contactors_closed=not self.bms.isShutdown(),
                          torque_request_Nm=torques, current_request_A=currents)

        # bms reads the pack once per its own sample period (bms.sample_period_s, 50 ms), not every tick:
        # voltage/temperature faults latch a shutdown, overpower is only flagged
        self.bms.updateFromPack(self.battery, control_period_s)

        # negative motor torque is regen braking: the friction brakes only make up the rest of the pedal
        self.brake.update(bps_percent, regen_torque_Nm=max(0.0, -self.getWheelTorque_Nm()))
        self.chassis.update(self.getWheelTorque_Nm(), self.brake.getFrontWheelTorque_Nm(), self.brake.getRearWheelTorque_Nm(),
                            self.getDrivelineInertia_kgm2(), self.getMass_kg(), self.tire, control_period_s,
                            steering_angle_rad=steering_angle_rad)

        return self.torque_feedback_Nm

    # Run as many inverter current-control periods as fit in duration_s;
    # e.g. 260 for one 10 ms VCU loop at 26 kHz. Commands are held throughout.
    def advance(self, duration_s, apps_percent=0.0, torque_request_Nm=None, current_request_A=None, *, bps_percent=0.0,
                steering_angle_rad=0.0):
        # round, not int: 0.01 / 0.0001 is 99.99999999999999 in floating point
        for _ in range(round(duration_s / self.getControlPeriod_s())):
            self.update(apps_percent, torque_request_Nm=torque_request_Nm, current_request_A=current_request_A,
                        bps_percent=bps_percent, steering_angle_rad=steering_angle_rad)
        return self.torque_feedback_Nm

    # every corner for one control period, then the battery with all the inverters' dc current.
    # contactors open: no dc bus, so the inverters stop switching and the motors just spin with the car
    def updateDrives(self, motor_speed_radps, contactors_closed, torque_request_Nm=None, current_request_A=None):
        control_period_s = self.getControlPeriod_s()
        bus_voltage_V = self.battery.terminal_voltage_V if contactors_closed else 0.0

        for i, (motor, inverter) in enumerate(zip(self.motors, self.inverters)):
            request_A = (current_request_A[i] if current_request_A is not None else
                         motor.q_current_for_torque_A(torque_request_Nm[i]))
            self.last_current_request_A[i] = request_A

            # the car sets the motor's speed (through the wheels and gearbox)
            motor.step(phase_voltages_V=inverter.phase_voltages_V if contactors_closed else None,
                       speed_radps=motor_speed_radps, dt_s=control_period_s)
            inverter.step(current_request_A=request_A,
                          d_current_A=motor.average_d_current_A, q_current_A=motor.average_q_current_A,
                          electrical_speed_radps=motor.electrical_speed_radps,
                          electrical_angle_rad=motor.electrical_angle_rad,
                          motor_power_W=motor.electrical_power_W, bus_voltage_V=bus_voltage_V, dt_s=control_period_s)

        self.battery.update(sum(inverter.dc_current_A for inverter in self.inverters), control_period_s)

    # motor torque through the gearbox, per wheel. every wheel is driven, the motors are shared out evenly
    # (4 hub motors: one each). the tires turn it into force in the chassis
    # the chassis still gives every wheel the same torque, so the motors' torques are averaged
    # TODO: each wheel gets its own motor's torque once the chassis has a wheel per corner (torque vectoring)
    # TODO: gearbox losses
    def getWheelTorque_Nm(self):
        return sum(self.torque_feedback_Nm) * self.gear_ratio / self.getWheelCount()

    # the motors' rotors spin gear_ratio times faster than the wheel, so each one adds Jm * gear_ratio^2 at the wheel
    def getDrivelineInertia_kgm2(self):
        return sum(motor.rotor_inertia_kgm2 for motor in self.motors) * self.gear_ratio ** 2 / self.getWheelCount()

    def getWheelCount(self):
        return 2 * self.chassis.wheels_per_axle

    # same as simrunner: car + battery
    # TODO: driver isn't in here (driver1.mass_kg is still a placeholder)
    def getMass_kg(self):
        return self.vehicle_mass_kg + self.battery.mass_kg

    # motors turn gear_ratio times faster than the wheels (which can slip now, so not the car's speed)
    # every motor spins at the front and rear wheels' average for now
    # TODO: each motor at its own wheel's speed
    def getMotorSpeed_radps(self):
        return self.chassis.getWheelSpeed_radps(self.tire.radius_m) * self.gear_ratio

    # one update covers one inverter current-control period
    # assuming control period is same for all inverters, so it uses first inverter
    def getControlPeriod_s(self):
        return self.inverters[0].control_period_s

    def _corner_requests(self, value):
        requests = [float(value)] * self.num_motors if isinstance(value, numbers.Real) else list(value)
        if len(requests) != self.num_motors or not all(math.isfinite(v) for v in requests):
            raise ValueError(f"Expected {self.num_motors} finite per-motor commands in FL, FR, RL, RR order")
        return requests

    # what each motor actually made over the last update (its torque_Nm). a new list, one per motor
    @property
    def torque_feedback_Nm(self):
        return [motor.torque_Nm for motor in self.motors]

    def getTorqueFeedback_Nm(self):
        return self.torque_feedback_Nm

    def getInverterDcCurrents_A(self):
        return [inverter.dc_current_A for inverter in self.inverters]
