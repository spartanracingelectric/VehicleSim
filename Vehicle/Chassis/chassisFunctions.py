"""Four-wheel planar (double-track) chassis.

derivatives() and its two helpers are the equations of motion, shared by both cars: the planar skidpad chassis
integrates them with RK4 (Functions/rk4.py), the electrical chassis through the Chassis class below.

The state is a list of 10 numbers, in this order:
    x_m, y_m, heading_rad                   where the chassis is and which way it points (world frame)
    speed_mps, lateral_speed_mps            its velocity, forward and to the left (chassis frame)
    yaw_rate_radps                          how fast it turns, positive to the left
    4 wheel speeds (rad/s)                  FL, FR, RL, RR
Corners are always in FL, FR, RL, RR order.
"""
import math


def tire_loads_N(chassis, speed_mps, x_acceleration_mps2, y_acceleration_mps2):
    """Normal load on each tire, FL, FR, RL, RR.

    Static weight plus aero downforce, moved to the rear when speeding up (and to the front when braking), and
    to the outside wheels when cornering. Quasi-static: no suspension, the load moves as soon as the chassis
    accelerates. A tire can lift off (0 N) but never pulls the chassis down.
    """
    weight_N = chassis.getWeight()
    longitudinal_transfer_N = chassis.mass * x_acceleration_mps2 * chassis.cg_height / chassis.wheelbase
    front_axle_N = weight_N * (1 - chassis.rear_weight_distribution) + chassis.aero.getFrontDownforce_N(speed_mps) - longitudinal_transfer_N
    rear_axle_N = weight_N * chassis.rear_weight_distribution + chassis.aero.getRearDownforce_N(speed_mps) + longitudinal_transfer_N

    # front_lateral_transfer: the front axle's share of the left/right transfer (the rest goes through the rear)
    front_lateral_transfer_N = chassis.front_lateral_transfer * chassis.mass * y_acceleration_mps2 * chassis.cg_height / chassis.front_track
    rear_lateral_transfer_N = (1 - chassis.front_lateral_transfer) * chassis.mass * y_acceleration_mps2 * chassis.cg_height / chassis.rear_track

    # turning left (positive lateral acceleration) loads the right-hand wheels
    front_left_N = max(0.0, front_axle_N / 2 - front_lateral_transfer_N)
    front_right_N = max(0.0, front_axle_N / 2 + front_lateral_transfer_N)
    rear_left_N = max(0.0, rear_axle_N / 2 - rear_lateral_transfer_N)
    rear_right_N = max(0.0, rear_axle_N / 2 + rear_lateral_transfer_N)
    return front_left_N, front_right_N, rear_left_N, rear_right_N


def corner_slips(chassis, speed_mps, lateral_speed_mps, yaw_rate_radps, wheel_speeds_radps, steer_angles_rad):
    """Each wheel's slip ratio and slip angle, FL, FR, RL, RR.

    Slip ratio: how much faster the tire's surface turns than the ground passes under it, positive when driving,
        negative when braking, -1 for a locked wheel. Below min_slip_speed it divides by min_slip_speed instead,
        so a parked chassis doesn't divide by zero.
    Slip angle (rad): the angle between where the wheel points and where it's actually going, positive when the
        wheel slides to the right (which makes a leftward force).
    """
    slip_ratios = []
    slip_angles_rad = []
    for i in range(4):
        wheel_x_m, wheel_y_m = chassis.getWheelPositions(i)    # from the CG: x forward, y to the left
        steer_rad = steer_angles_rad[i]

        # the ground velocity at this corner: the body's, plus what the yaw adds this far from the CG
        corner_forward_mps = speed_mps - yaw_rate_radps * wheel_y_m
        corner_sideways_mps = lateral_speed_mps + yaw_rate_radps * wheel_x_m

        # the same velocity in the wheel's own frame (turned by its steer angle)
        wheel_forward_mps = corner_forward_mps * math.cos(steer_rad) + corner_sideways_mps * math.sin(steer_rad)
        wheel_sideways_mps = -corner_forward_mps * math.sin(steer_rad) + corner_sideways_mps * math.cos(steer_rad)

        slip_angles_rad.append(-math.atan2(wheel_sideways_mps, wheel_forward_mps))
        tire_surface_speed_mps = wheel_speeds_radps[i] * chassis.wheel_radius
        slip_ratios.append((tire_surface_speed_mps - wheel_forward_mps) / max(abs(wheel_forward_mps), chassis.min_slip_speed))
    return slip_ratios, slip_angles_rad


def derivatives(state, chassis, *, steer_angles_rad, wheel_torques_Nm, x_acceleration_mps2, y_acceleration_mps2,
                external_yaw_moment_Nm=0.0):
    """How fast each part of the state is changing right now, and the forces behind it.

    state: the 10 numbers described at the top of this file.
    chassis: a Chassis; only its parameters (mass, geometry, tire, aero) are read.
    steer_angles_rad: each road wheel's angle (the rears are 0).
    wheel_torques_Nm: drive torque at each wheel, from the motors through the gearbox.
    x_acceleration_mps2, y_acceleration_mps2: what the load transfer uses. Callers pass the last step's,
        since this step's depend on the tire forces, which depend on the loads.
    external_yaw_moment_Nm: an extra yaw moment applied straight to the body (the skidpad's "oracle" torque
        vectoring; 0 for a real chassis).

    Returns (rates, outputs): rates in the same order as the state, and outputs, a dict of the per-wheel loads,
    forces, slips and grip-limit flags, and the body's accelerations.
    """
    _, _, heading_rad, speed_mps, lateral_speed_mps, yaw_rate_radps = state[:6]
    wheel_speeds_radps = state[6:10]

    loads_N = tire_loads_N(chassis, speed_mps, x_acceleration_mps2, y_acceleration_mps2)
    slip_ratios, slip_angles_rad = corner_slips(chassis, speed_mps, lateral_speed_mps, yaw_rate_radps,
                                                wheel_speeds_radps, steer_angles_rad)

    # each tire's force in its own frame, then turned into the chassis's frame by its steer angle
    longitudinal_x_forces_N = []    # tire frame: along the wheel (turns with the steering)
    lateral_y_forces_N = []         # tire frame: across the wheel
    car_x_forces_N = []             # chassis frame: along the chassis
    car_y_forces_N = []             # chassis frame: across the chassis, positive to the left
    at_grip_limit = []
    for i in range(4):
        longitudinal_x_N, lateral_y_N = chassis.tire.calculateForces(loads_N[i], slip_ratios[i], slip_angles_rad[i])
        at_grip_limit.append(bool(chassis.tire.isAtGripLimit()))    # read right after this wheel's call
        longitudinal_x_forces_N.append(longitudinal_x_N)
        lateral_y_forces_N.append(lateral_y_N)

        cos_steer, sin_steer = math.cos(steer_angles_rad[i]), math.sin(steer_angles_rad[i])
        car_x_forces_N.append(longitudinal_x_N * cos_steer - lateral_y_N * sin_steer)
        car_y_forces_N.append(longitudinal_x_N * sin_steer + lateral_y_N * cos_steer)

    # each force turns the chassis about its CG: sideways forces ahead of the CG and forward forces on the right
    # turn it left (positive yaw)
    wheel_positions_m = [chassis.getWheelPositions(i) for i in range(4)]
    yaw_moment_Nm = sum(car_y_N * wheel_x_m - car_x_N * wheel_y_m
                        for car_x_N, car_y_N, (wheel_x_m, wheel_y_m)
                        in zip(car_x_forces_N, car_y_forces_N, wheel_positions_m)) + external_yaw_moment_Nm

    drag_N = chassis.aero.getDrag_N(speed_mps)
    rolling_resistance_N = chassis.rolling_resistance * sum(loads_N) if speed_mps > 0 else 0.0    # only while rolling

    # the body's accelerations, then the rates of its velocity in the turning chassis frame (they add the
    # centripetal terms lateral_speed * yaw_rate and speed * yaw_rate)
    x_acceleration_this_step_mps2 = (sum(car_x_forces_N) - drag_N - rolling_resistance_N) / chassis.mass
    y_acceleration_this_step_mps2 = sum(car_y_forces_N) / chassis.mass
    speed_rate_mps2 = x_acceleration_this_step_mps2 + lateral_speed_mps * yaw_rate_radps
    lateral_speed_rate_mps2 = y_acceleration_this_step_mps2 - speed_mps * yaw_rate_radps
    yaw_acceleration_radps2 = yaw_moment_Nm / chassis.yaw_inertia

    # the chassis's velocity turned into the world frame, which moves its position
    x_rate_mps = speed_mps * math.cos(heading_rad) - lateral_speed_mps * math.sin(heading_rad)
    y_rate_mps = speed_mps * math.sin(heading_rad) + lateral_speed_mps * math.cos(heading_rad)

    # each wheel: its drive torque against the tire pushing back on it, through the wheel's and the motor
    # rotor's inertia
    wheel_accelerations_radps2 = [(drive_Nm - longitudinal_x_N * chassis.wheel_radius) / chassis.getWheelSpinInertia()
                                  for drive_Nm, longitudinal_x_N in zip(wheel_torques_Nm, longitudinal_x_forces_N)]

    rates = [x_rate_mps, y_rate_mps, yaw_rate_radps,
             speed_rate_mps2, lateral_speed_rate_mps2, yaw_acceleration_radps2,
             *wheel_accelerations_radps2]
    outputs = {
        "tire_loads_N": loads_N,
        "longitudinal_x_forces_N": longitudinal_x_forces_N,
        "lateral_y_forces_N": lateral_y_forces_N,
        "slip_ratios": slip_ratios,
        "slip_angles_rad": slip_angles_rad,
        "at_grip_limit": at_grip_limit,
        "x_acceleration_mps2": x_acceleration_this_step_mps2,
        "y_acceleration_mps2": y_acceleration_this_step_mps2,
    }
    return rates, outputs


class Chassis:
    """The body and four wheels, stepped once per control period with one explicit Euler step.

    Models: everything in derivatives() above (each wheel's spin from its own drive torque and tire force,
        tire forces from per-corner slip ratio and slip angle, front/rear and left/right load transfer, aero drag
        and downforce, rolling resistance, Ackermann steering, body speed, sideways speed, yaw and position),
        plus friction brakes on each wheel. A brake only slows its wheel to a stop, never spins it backwards, and
        the car only rolls forwards.
    Not modeled: suspension and roll dynamics (load transfer is quasi-static, from the last step's acceleration).

    The skidpad runners integrate the same equations with RK4 at 0.5 ms; here one Euler step per period
    (38 us in the electrical car) is fine.

    Parameters (both cars use the same ones, so they can share one set of numbers):
        mass                        the whole car, kg (battery included)
        rear_weight_distribution    share of the weight on the rear axle when parked, 0 to 1
        cg_height                   centre of gravity height, m
        wheelbase                   front axle to rear axle, m
        front_track, rear_track     distance between the two wheels of that axle, m
        front_lateral_transfer      front axle's share of the left/right load transfer in a corner, 0 to 1
        yaw_inertia                 resistance to turning about the vertical axis, kg m^2
        wheel_radius                rolling radius, m
        wheel_inertia               one wheel + tire + hub + brake rotor, kg m^2
        driveline_inertia           a drive motor's rotor as felt at its wheel (rotor inertia * gear ratio^2), kg m^2
        rolling_resistance          rolling resistance force / normal load
        min_slip_speed              slip ratio divides by speed; below this it divides by this instead, m/s
        tire, aero, steering        the tire model (all four wheels), drag/downforce, steering geometry
    State (end of the last step), corners in FL, FR, RL, RR order:
        speed_mps, lateral_speed_mps    body velocity, forward and to the left
        yaw_rate_radps, heading_rad, x_m, y_m, distance_m
        wheel_speeds_radps              four
    Flows (over the last step):
        x_acceleration_mps2, y_acceleration_mps2
        tire_loads_N, longitudinal_x_forces_N, lateral_y_forces_N, slip_ratios, slip_angles_rad   four each
        steer_angles_rad                four (the rears are 0)
        is_traction_limited             a tire is at the top of its force curve (more torque just spins or locks
                                        the wheel). Traction control is the VCU firmware's, so nothing here stops it
    """

    def __init__(self, *, mass, rear_weight_distribution, cg_height, wheelbase, front_track, rear_track,
                 front_lateral_transfer, yaw_inertia, wheel_radius, wheel_inertia, driveline_inertia,
                 rolling_resistance, min_slip_speed, tire, aero, steering):
        self.mass = mass
        self.rear_weight_distribution = rear_weight_distribution
        self.cg_height = cg_height
        self.wheelbase = wheelbase
        self.front_track = front_track
        self.rear_track = rear_track
        self.front_lateral_transfer = front_lateral_transfer
        self.yaw_inertia = yaw_inertia
        self.wheel_radius = wheel_radius
        self.wheel_inertia = wheel_inertia
        self.driveline_inertia = driveline_inertia
        self.rolling_resistance = rolling_resistance
        self.min_slip_speed = min_slip_speed
        self.tire = tire
        self.aero = aero
        self.steering = steering
        self.reset()

    # ---- geometry, from the parameters

    # the CG sits rear_weight_distribution of the wheelbase behind the front axle
    def getCgToFrontAxle(self):
        return self.wheelbase * self.rear_weight_distribution

    def getCgToRearAxle(self):
        return self.wheelbase * (1 - self.rear_weight_distribution)

    # the track of wheel i's axle (FL, FR, RL, RR = 0, 1, 2, 3)
    def getTrack(self, wheelIndex):
        if wheelIndex in [0, 1]:
            return self.front_track
        elif wheelIndex in [2, 3]:
            return self.rear_track

    # wheel i's position from the CG: (x forward, y to the left)
    def getWheelPositions(self, wheelIndex):
        if wheelIndex == 0:
            return (self.getCgToFrontAxle(), self.front_track / 2)
        if wheelIndex == 1:
            return (self.getCgToFrontAxle(), -(self.front_track / 2))
        if wheelIndex == 2:
            return (-self.getCgToRearAxle(), self.rear_track / 2)
        if wheelIndex == 3:
            return (-self.getCgToRearAxle(), -(self.rear_track / 2))

    def getWeight(self):
        return 9.81 * self.mass

    # each tire's load when parked, FL, FR, RL, RR
    def getStaticTireLoadAll(self):
        return [self.getStaticTireLoadsPerTire(i) for i in range(4)]

    def getStaticTireLoadsPerTire(self, wheelIndex):
        if wheelIndex in [0, 1]:
            return (self.getWeight() * (1 - self.rear_weight_distribution)) / 2
        elif wheelIndex in [2, 3]:
            return (self.getWeight() * self.rear_weight_distribution) / 2

    # what a wheel's drive torque has to spin up: the wheel and its motor's rotor
    def getWheelSpinInertia(self):
        return self.wheel_inertia + self.driveline_inertia

    # ---- running the chassis

    def reset(self, *, speed_mps=0.0):
        """Rolling straight along +x at speed_mps, wheels turning with the car (no slip)."""
        self.speed_mps = float(speed_mps)
        self.lateral_speed_mps = 0.0
        self.yaw_rate_radps = 0.0
        self.heading_rad = 0.0
        self.x_m = 0.0
        self.y_m = 0.0
        self.distance_m = 0.0
        self.wheel_speeds_radps = [self.speed_mps / self.wheel_radius] * 4

        self.x_acceleration_mps2 = 0.0
        self.y_acceleration_mps2 = 0.0
        self.tire_loads_N = self.getStaticTireLoadAll()
        self.longitudinal_x_forces_N = [0.0] * 4
        self.lateral_y_forces_N = [0.0] * 4
        self.slip_ratios = [0.0] * 4
        self.slip_angles_rad = [0.0] * 4
        self.steer_angles_rad = [0.0] * 4
        self.is_traction_limited = False

    def step(self, *, drive_torques_Nm, brake_torques_Nm, steering_angle_rad=0.0, dt_s):
        """Advance dt_s with these torques at each wheel (FL, FR, RL, RR) and this steering angle.

        drive_torques_Nm: from the motors through the gearbox, per wheel (negative is regen).
        brake_torques_Nm: the most each friction brake can hold, per wheel (>= 0).
        steering_angle_rad: the steering input; the steering geometry turns it into the two front
            road-wheel angles (positive turns left).
        """
        front_left_rad, front_right_rad = self.steering.getWheelAngles_rad(steering_angle_rad)
        self.steer_angles_rad = [front_left_rad, front_right_rad, 0.0, 0.0]

        state = [self.x_m, self.y_m, self.heading_rad, self.speed_mps, self.lateral_speed_mps, self.yaw_rate_radps,
                 *self.wheel_speeds_radps]
        # load transfer uses last step's accelerations (this step's aren't known until the tires have pushed)
        rates, outputs = derivatives(state, self, steer_angles_rad=self.steer_angles_rad,
                                     wheel_torques_Nm=list(drive_torques_Nm),
                                     x_acceleration_mps2=self.x_acceleration_mps2,
                                     y_acceleration_mps2=self.y_acceleration_mps2)
        (x_rate_mps, y_rate_mps, heading_rate_radps,
         speed_rate_mps2, lateral_speed_rate_mps2, yaw_acceleration_radps2) = rates[:6]
        wheel_accelerations_radps2 = rates[6:]

        # each wheel spins up or down from its drive torque and tire force, then its brake slows it, at most to a stop
        wheel_inertia_kgm2 = self.getWheelSpinInertia()
        self.wheel_speeds_radps = [
            max(0.0, float(wheel_radps + wheel_acceleration_radps2 * dt_s) - brake_Nm / wheel_inertia_kgm2 * dt_s)
            for wheel_radps, wheel_acceleration_radps2, brake_Nm
            in zip(self.wheel_speeds_radps, wheel_accelerations_radps2, brake_torques_Nm)]

        # body (it only rolls forwards)
        self.x_m += float(x_rate_mps) * dt_s
        self.y_m += float(y_rate_mps) * dt_s
        self.heading_rad += float(heading_rate_radps) * dt_s
        self.speed_mps = max(0.0, self.speed_mps + float(speed_rate_mps2) * dt_s)
        self.lateral_speed_mps += float(lateral_speed_rate_mps2) * dt_s
        self.yaw_rate_radps += float(yaw_acceleration_radps2) * dt_s
        self.distance_m += self.speed_mps * dt_s

        # float(): the tire models use numpy, its numbers are slow if they leak into the motors' 5 us substeps
        self.x_acceleration_mps2 = float(outputs["x_acceleration_mps2"])
        self.y_acceleration_mps2 = float(outputs["y_acceleration_mps2"])
        self.tire_loads_N = [float(f) for f in outputs["tire_loads_N"]]
        self.longitudinal_x_forces_N = [float(f) for f in outputs["longitudinal_x_forces_N"]]
        self.lateral_y_forces_N = [float(f) for f in outputs["lateral_y_forces_N"]]
        self.slip_ratios = [float(s) for s in outputs["slip_ratios"]]
        self.slip_angles_rad = [float(a) for a in outputs["slip_angles_rad"]]
        self.is_traction_limited = any(outputs["at_grip_limit"])
