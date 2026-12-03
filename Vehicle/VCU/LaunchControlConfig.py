# launch control: holds each wheel at the slip ratio where the tire makes the most force
# (full pedal is ~4900 N of drive vs ~3400 N of grip, so the wheels spin without it)
#
#   one PI per wheel: error = target_slip - slip
#   command = clamp(driver + Kp*error + Ki*integral, 0, driver)   <- can only cut torque, never add
#
# engages above engage_slip, lets go after slip stays under release_slip for release_hold_s
# worth about +3% / ~0.1 s over 75 m on the AWD car in a straight line, should matter more out of corners


class LaunchControlConfig:
    def __init__(self, target_slip_ratio=0.10, engage_slip_ratio=None, release_slip_ratio=None,
                 kp_A_per_slip=600.0, ki_A_per_slip_s=4000.0, loop_period_s=0.001,
                 release_hold_s=0.25, min_speed_mps=0.3, num_wheels=4):
        if not 0 < target_slip_ratio < 1:
            raise ValueError(f"target_slip_ratio must be in (0, 1), got {target_slip_ratio}")
        # thresholds scale with the target (0.10 -> engage 0.15, release 0.05)
        if engage_slip_ratio is None:
            engage_slip_ratio = target_slip_ratio * 1.5
        if release_slip_ratio is None:
            release_slip_ratio = target_slip_ratio * 0.5
        if release_slip_ratio > target_slip_ratio:
            raise ValueError("release_slip_ratio must be <= target_slip_ratio")
        if engage_slip_ratio < target_slip_ratio:
            raise ValueError("engage_slip_ratio must be >= target_slip_ratio")
        if loop_period_s <= 0:
            raise ValueError("loop_period_s must be > 0")
        if kp_A_per_slip < 0 or ki_A_per_slip_s < 0:
            raise ValueError("gains can't be negative")

        self.target_slip_ratio = target_slip_ratio
        self.engage_slip_ratio = engage_slip_ratio
        self.release_slip_ratio = release_slip_ratio
        self.kp_A_per_slip = kp_A_per_slip
        self.ki_A_per_slip_s = ki_A_per_slip_s
        self.loop_period_s = loop_period_s
        self.release_hold_s = release_hold_s
        # slip is just noise below this speed, so stay off
        self.min_speed_mps = min_speed_mps
        self.num_wheels = num_wheels

        self.reset()

    def reset(self):
        self.integral_A = [0.0] * self.num_wheels
        self.engaged = [False] * self.num_wheels
        self.below_release_s = [0.0] * self.num_wheels
        self.command_A = [0.0] * self.num_wheels
        self.slip_ratio = [0.0] * self.num_wheels
        self.time_to_next_loop_s = 0.0
        self.ever_engaged = False

    def update(self, slip_ratios, driver_request_A, speed_mps, dt_s):
        # call every sim tick, recomputes on its own loop period. returns A per wheel, FL FR RL RR
        if self.time_to_next_loop_s < dt_s / 2:
            self.runLoop(slip_ratios, driver_request_A, speed_mps, self.loop_period_s)
            self.time_to_next_loop_s += self.loop_period_s
        self.time_to_next_loop_s -= dt_s
        return list(self.command_A)

    def runLoop(self, slip_ratios, driver_request_A, speed_mps, dt_s):
        driver_A = self._perWheel(driver_request_A)
        self.slip_ratio = list(slip_ratios)

        for i in range(self.num_wheels):
            slip = slip_ratios[i]
            request_A = driver_A[i]

            # too slow or off the pedal: pass the driver through
            if speed_mps < self.min_speed_mps or request_A <= 0.0:
                self.engaged[i] = False
                self.integral_A[i] = 0.0
                self.below_release_s[i] = 0.0
                self.command_A[i] = request_A
                continue

            self._updateEngagement(i, slip, dt_s)

            if not self.engaged[i]:
                self.integral_A[i] = 0.0
                self.command_A[i] = request_A
                continue

            error = self.target_slip_ratio - slip
            unsaturated_A = request_A + self.kp_A_per_slip * error + self.integral_A[i]
            command_A = max(0.0, min(request_A, unsaturated_A))

            # anti-windup: don't integrate while pinned at a limit
            saturated_high = unsaturated_A > request_A and error > 0
            saturated_low = unsaturated_A < 0.0 and error < 0
            if not (saturated_high or saturated_low):
                self.integral_A[i] += self.ki_A_per_slip_s * error * dt_s
                # integral can only cut
                self.integral_A[i] = max(-request_A, min(0.0, self.integral_A[i]))

            self.command_A[i] = command_A

    def _updateEngagement(self, i, slip, dt_s):
        if not self.engaged[i]:
            if slip > self.engage_slip_ratio:
                self.engaged[i] = True
                self.ever_engaged = True
                self.below_release_s[i] = 0.0
            return
        # let go only after slip stays under release long enough
        if slip < self.release_slip_ratio:
            self.below_release_s[i] += dt_s
            if self.below_release_s[i] >= self.release_hold_s:
                self.engaged[i] = False
                self.integral_A[i] = 0.0
        else:
            self.below_release_s[i] = 0.0

    def _perWheel(self, value):
        if isinstance(value, (list, tuple)):
            if len(value) != self.num_wheels:
                raise ValueError(f"expected {self.num_wheels} values in FL, FR, RL, RR order")
            return [float(v) for v in value]
        return [float(value)] * self.num_wheels

    def isEngaged(self):
        return any(self.engaged)

    def getCommands_A(self):
        return list(self.command_A)
