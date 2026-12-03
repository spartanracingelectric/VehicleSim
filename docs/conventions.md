# Code conventions

Every part of VehicleSim follows the same rules, so you can read one part and
know how the others work. This document is the rule set. The code does not all
follow it yet; the [migration](#migration) section lists what changes and in
which order.

When a rule and existing code disagree, the rule wins for new code. Do not copy
an old pattern just because the neighboring file uses it.

## 1. Naming

### Style

| What | Style | Example |
|---|---|---|
| Functions, methods, variables, attributes | `snake_case` | `step`, `bus_voltage_V`, `is_shutdown` |
| Classes | `CapWords`, acronyms all caps (PEP 8) | `Motor`, `Inverter`, `BMS`, `VCU` |
| Constants | `UPPER_SNAKE_CASE` | `MAX_VOLTAGE_RATIO`, `G_MPS2` |
| Module files | `camelCase.py` | `motorFunctions.py`, `amkDd5.py`, `skidpadAnalysis.py` |
| A part's class | `<part>Functions.py` in the part's folder | `Motor/motorFunctions.py`, `Inverter/inverterFunctions.py` |
| A config | the product's name, camelCase, in `Configs/` | `Motor/Configs/amkDd5.py`, `Inverter/Configs/vescSrInverter.py` |

Every name in use now, with its meaning and SR18 value, is listed in
[parameter_names.md](parameter_names.md), with a column for proposed new names.

File names are the one place that is not snake_case. The car itself keeps
class `VehicleConfig` (in `Vehicle/VehicleFunctions.py`), since `Vehicle.Vehicle.Vehicle`
reads badly. Renaming the existing
package folders (`Vehicle/Motor/`, ...) is out of scope here; it changes every
import and is decided separately.

### Units go in the name

Every physical quantity ends in its unit. The unit keeps its normal symbol
case, which is the one deliberate exception to lowercase snake_case:
`torque_Nm`, not `torque_nm`.

| Suffix | Unit | Suffix | Unit |
|---|---|---|---|
| `_s` | seconds | `_A` | amps, peak unless the name says `_Arms` |
| `_m` | meters | `_V` | volts |
| `_mps` | m/s | `_W`, `_kW` | watts |
| `_mps2` | m/s² | `_kWh`, `_Ah` | energy, charge |
| `_rad`, `_deg` | angle | `_ohm`, `_H`, `_Wb` | resistance, inductance, flux linkage |
| `_radps`, `_rpm` | angular speed | `_N`, `_Nm` | force, torque |
| `_kg`, `_kgm2` | mass, inertia | `_Pa` | pressure |
| `_C`, `_K` | temperature, temperature difference | `_mV`, `_mA`, `_cV` | sensor/CAN scaled units |
| `_percent` | 0 to 100 | `_fraction` | 0 to 1 |

Dimensionless quantities have no suffix, but the name must say what they are:
`slip_ratio`, `gear_ratio`, `soc_fraction` (never a bare `soc`, which hides
whether it is 0..1 or 0..100).

### Descriptive names, not equation symbols

Public attributes and parameters use words:

| Not | Use |
|---|---|
| `id`, `iq` | `d_current_A`, `q_current_A` |
| `Te` | `torque_Nm` |
| `wm` | `speed_radps` |
| `Rs`, `Ld`, `Lq`, `lambda_f`, `Np` | `phase_resistance_ohm`, `d_inductance_H`, `q_inductance_H`, `flux_linkage_Wb`, `pole_count` |
| `mass`, `wheelbase` | `mass_kg`, `wheelbase_m` |

Inside a method that implements an equation, short local symbols are fine and
make the math readable. Bind them at the top and cite the equation:

```python
def _current_derivatives(self, vd_V, vq_V, we_radps):
    # PMSM voltage equations in the rotor frame
    Rs, Ld, Lq = self.phase_resistance_ohm, self.d_inductance_H, self.q_inductance_H
    id_A, iq_A = self.d_current_A, self.q_current_A
    did_dt = (vd_V - Rs * id_A + we_radps * Lq * iq_A) / Ld
    ...
```

### Word choices

- Booleans start with `is_`, `has_` or `can_`: `is_shutdown`, `is_voltage_saturated`.
- Methods are verbs: `step`, `reset`, `forces`. A method that only returns an
  attribute does not exist (see [outputs](#4-outputs)).
- The timestep is always `dt_s`. Not `delta_t`, `dt`, or `period`.
- Corner order is always FL, FR, RL, RR, index 0 to 3. Per-corner values are
  lists of four in that order.

## 2. One class per part

A part is something on the car: motor, inverter, battery, BMS, brakes, tire,
chassis, VCU. Each part is one class, named after the thing, with no suffix:

```python
class Motor: ...      # not MotorConfig
class Inverter: ...   # not InverterConfig
```

The constructor takes the part's parameters, stores them, and calls
`reset()`. Parameters are never changed after construction. Everything
that changes while the simulation runs is state, and `reset()` creates all of
it. Reading `__init__` and `reset()` tells you everything the part owns.

The suffix `Config` is reserved for a plain parameter object that has no state
and no `step`, if one is ever needed.

### Config modules make fresh parts

A file in `Configs/` exports a function that returns a new part, not a shared
module-level instance. Keyword arguments override single parameters, so a test
changes a setting by building a variant instead of editing a part after the
fact:

```python
# Vehicle/Motor/Configs/amkDd5.py
def amk_dd5(**overrides) -> Motor:
    """AMK DD5-14-10-POW, from amk_motor_datasheet.pdf."""
    parameters = dict(phase_resistance_ohm=0.0675, ...)
    parameters.update(overrides)
    return Motor(**parameters)
```

```python
motors = [amk_dd5() for _ in range(4)]                   # four independent motors, no deepcopy
fine = amk_dd5(max_substep_s=2e-6)                       # a variant for one test
inverters = [vesc_sr_inverter(motor) for motor in motors]
```

A shared instance has to be `deepcopy`'d by every user, and forgetting once
makes two cars share state. A function cannot be shared by accident.

A config may take another part to copy its parameters at construction, as
`vesc_sr_inverter(motor)` copies the motor's inductances and flux linkage the
way VESC motor detection does. It reads parameters only, never state, and
the two parts stay independent afterwards.

## 3. The step contract

Every part has the same three methods, with the same meaning:

| Method | Does | Returns |
|---|---|---|
| `__init__(**parameters)` | store parameters, then `reset()` | |
| `reset(**initial_state)` | put every state attribute back to its starting value | `None` |
| `step(*, inputs..., dt_s)` | advance exactly `dt_s` seconds | `None` |

Rules for `step`:

1. **Keyword-only inputs, each with units.**
   `inverter.step(current_request_A=..., bus_voltage_V=..., dt_s=...)`.
   No positional argument lists of eight values.
2. **Inputs are numbers, not other parts.** The inverter gets
   `d_current_A`, `q_current_A`, `speed_radps` and `angle_rad`, not the motor
   object. The parent (the car) reads one part's outputs and passes them to the
   next. That way the car's `step` is the one place that shows how the parts
   connect, and each part can be tested alone.
3. **It returns nothing.** Results are read from attributes afterwards. One
   way to get a value, not two.
4. **It advances exactly `dt_s`.** A part that needs finer internal steps
   divides `dt_s` into a whole number of substeps itself (round, then recompute
   the substep so they fill `dt_s` exactly).

A part with a fixed internal rate (the VCU's 10 ms loop, the BMS's 50 ms
sample) still takes `step(dt_s=...)` at the caller's rate and keeps its own
timer, holding its outputs between its own updates.

## 4. Outputs

Outputs are public attributes, updated by `step`. There are exactly two kinds,
and each attribute's docstring entry says which one it is:

| Kind | Meaning | Examples |
|---|---|---|
| **State** | the value at the end of the step | `speed_radps`, `soc_fraction`, `thermal.temp_C`, `is_shutdown` |
| **Flow** | the average over the whole step | `torque_Nm`, `copper_loss_W`, `dc_current_A`, `heat_W` |

A flow is never "the last substep". If a part substeps internally, it averages
its own flows. When a quantity is needed both ways, the state keeps the plain
name and the flow gets an `average_` prefix: `motor.q_current_A` is the current
at the end of the step, `motor.average_q_current_A` its average over the step
(what the inverter's current sensors read). This keeps every output on the part that produces it: motor
copper loss on the motor, inverter loss on the inverter, pack heat on the
battery. The car only owns quantities that are about the whole car
(`mass_kg`, `driveline_inertia_kgm2`).

Further rules:

- **One owner per quantity.** A value is stored in one place. Other code reads
  it there; it is not copied onto a second object under a new name.
- **No trivial getters.** Read `motor.torque_Nm`, not `motor.getTorque_Nm()`.
- **No `@property`.** Reading an attribute never runs code behind the scenes:
  - a value worked out only from parameters is computed once in `__init__`
    and stored as a plain attribute (`car.mass_kg`, `car.driveline_inertia_kgm2`);
  - a value worked out from changing state is a method, called with `()`, so
    the brackets show it's computed on every call (`car.motor_speed_radps()`,
    `motor.electrical_angle_rad()`), and so is one that takes arguments
    (`tire.peak_lateral_N(normal_load_N)`);
  - a value that only copies another part's is not repeated: read it where it
    lives (`motor.thermal.temp_C`).
- **Lists are replaced, never mutated in place.** `step` assigns a new list
  (`self.torque_Nm = [...]`) so a caller who kept the old list keeps the old
  values.
- **Logs and history are the caller's job.** Parts don't keep history lists
  for plotting; runners record what they need.

## 5. Interchangeable parts

Parts that can be swapped (tires, chassis models) share an interface written
as a `typing.Protocol` in one module, so the shared methods and their
arguments are written down in one place.

```python
class Tire(Protocol):
    radius_m: float
    is_at_grip_limit: bool                # state, from the last forces() call

    def forces(self, *, normal_load_N: float, slip_ratio: float,
               slip_angle_rad: float, dt_s: float) -> tuple[float, float]:
        """Return (longitudinal_force_N, lateral_force_N)."""
```

Every implementation accepts every argument in the protocol, even one it
ignores (a tire with no force filter still accepts `dt_s`).

### Sign conventions

All parts use the same axes (ISO vehicle frame):

- x forward, y left, z up. Yaw and yaw rate are positive turning left.
- Slip ratio = (ω·r − vx) / max(|vx|, minimum slip speed). Positive when
  driving, negative when braking, −1 for a locked wheel.
- A positive slip angle gives a positive (leftward) lateral force.
- Motor torque and current are positive when driving forward. Battery current
  is positive when discharging.

A model whose source data uses a different convention converts it inside its
own code, with a comment saying so, so every caller sees the shared convention.

## 6. No argument checks

Parts don't check their parameters or inputs: no `if ...: raise ValueError`
in `__init__` or `step`, and no tests that only expect such an error. A bad
value fails wherever Python itself fails on it. Keep the code to the physics
and the wiring.

## 7. Documentation

Each part's class docstring has these sections:

```python
class Motor:
    """Permanent-magnet synchronous motor in the rotor (dq) frame.

    Models: ...                    what physics is included
    Not modeled: ...               what is deliberately left out
    Parameters: name_unit, meaning, one line each
    State: name_unit, meaning
    Flows (average over the last step): name_unit, meaning
    """
```

In `Configs/` files, every number says where it came from (datasheet, test,
log, other team). A number nobody has measured is marked `# PLACEHOLDER:` with
what would replace it, so they can be found with one search.

Comments explain why, not what. Remove comments that describe past versions
of the code ("used to...", "the old ...") once the change is merged; history
belongs in Git.

## 8. Tests

- One file per part: `tests/test_motor.py`, `tests/test_inverter.py`, ...
- Plain functions, not classes. Each one: build the part, set inputs, `step`,
  read outputs, assert.
- Test a part on its own by passing numbers to `step`. Integration tests
  through the car go in `tests/test_car_*.py`.

## Migration

The existing code moves to these rules one part per commit, with the full test
suite passing after each commit.

### Order

1. **Motor and Inverter.** Done: `Vehicle/Motor/motorFunctions.py` (`Motor`,
   `WindingThermal`), `Vehicle/Inverter/inverterFunctions.py` (`Inverter`), configs
   `Motor/Configs/amkDd5.py` (`amk_dd5()`) and `Inverter/Configs/vescSrInverter.py`
   (`vesc_sr_inverter(motor)`).
   One behavior change: each period the motor runs first and the inverter
   samples at the end of it, so a new current request reaches the motor one
   38 µs period later, as on the VESC. Otherwise the results match the old code
   to about 1e-14 Nm, shifted by that one period.
2. **Battery and BMS.**
3. **Brakes, VCU, chassis, tires** (adds the `Tire` protocol and fixes
   `PacejkaR20TireConfig.calculateForces` not accepting `dt_s`).
   Chassis done: `ChassisConfig` (two axles) is replaced by `Chassis` in
   `Vehicle/Chassis/chassisFunctions.py`, a stateful class with `reset()` and
   `step()` on the four-wheel planar equations, built by
   `Chassis/Configs/sr18Chassis.py`. The brakes take regen per wheel
   (`update(bps, regen_torques_Nm=[4])`, `getWheelTorques_Nm()`); the rest of
   the brake migration is still to do.
   Results: identical to the old chassis while no wheel spins (30% throttle
   matches exactly). Under wheelspin each motor now turns at its own wheel's
   speed instead of the front/rear average: at the same mass the 75 m accel
   went from 4.38 s to 3.97 s and peak pack power from 157 kW to 117 kW.
   Separately, the pack mass became 63.5 kg (140 lb, was 50.8 kg).
4. **The electrical car.** Done ahead of steps 2 and 3: `VehicleConfig` keeps
   its class name (the file is `Vehicle/VehicleFunctions.py`). One `step(*, dt_s, ...)` replaces
   `update()` and `advance()` (any whole number of control periods), the
   car-level getters became attributes computed once or methods, and per-motor
   values are read from the parts. It still calls the battery, BMS and brakes through their old methods until
   those parts migrate; their `reset()` is added then. No behavior change from
   this step (the chassis swap in step 3 does change results, see there).
5. **The planar car**, steering, aero, driver, rear TV and the simulation
   runners.

### External users

SRE-VCU's SIL (`dev/sil/sre_test/vehicle.py`, `log.py`,
`tests/test_mech_to_elec.py`) reads VehicleSim attributes directly. It still
uses the older single-motor API (`vehicle.motor`, `vehicle.inverter`, a scalar
`torque_feedback_Nm`), which the four-motor car no longer has, so it needs an
update regardless. Update it in the same change as each rename that touches
it, rather than keeping long-lived aliases here.

### Main renames

| Now | Becomes |
|---|---|
| `MotorConfig` (`MotorConfig.py`) | `Motor` (`motorFunctions.py`) ✓ |
| `InverterConfig` (`InverterConfig.py`) | `Inverter` (`inverterFunctions.py`) ✓ |
| `amk_dd5` instance (`amk_dd5.py`) | `amk_dd5()` (`amkDd5.py`) ✓ |
| `vesc_srinverter` instance (`vesc_srinverter.py`) | `vesc_sr_inverter(motor)` (`vescSrInverter.py`) ✓ |
| `motor.id`, `iq`, `Te`, `wm`, `theta_m`, `P_copper`, `T_winding_C` | `d_current_A`, `q_current_A`, `torque_Nm`, `speed_radps`, `angle_rad`, `copper_loss_W`, `thermal.temp_C` ✓ |
| `motor.update_from_phase_voltages`, `set_wm`, `turnOff` | `motor.step(phase_voltages_V=..., speed_radps=..., dt_s=...)`, `None` voltages = off ✓ |
| `inverter.updateCurrentControl`, `measureCurrents`, `updatePower`, `turnOff` | `inverter.step(...)`, bus voltage 0 = off ✓ |
| `inverter.updateVoltage`, `updateSwitching`, `getCarrier` | `modulate(...)`, `switch(...)`, `carrier(...)` ✓ |
| `TractiveBatteryPack` | `Battery` (`Cell` stays) |
| `BMSConfig` | `BMS`; `BMSModel` folds into it |
| `BrakeConfig` | `Brakes` |
| `ChassisConfig` (`ChassisConfig.py`), `chassis1` | `Chassis` (`chassisFunctions.py`), `sr18_chassis(...)` (`sr18Chassis.py`) ✓ |
| `TireConfig` | `DugoffTire` |
| `MagicFormulaTireConfig` | `MagicFormulaTire` |
| `PacejkaR20TireConfig` | `PacejkaR20Tire` |
| `VCUConfig` | `VCU` |
| `RearTVConfig` | `RearTorqueVectoring` |
| `TorqueLimitConfig` | `TorqueLimits` |
| `AeroConfig`, `SteeringConfig` | `Aero`, `Steering` |
| `SkidPadDriverConfig` | `SkidpadDriver` |
| `VehicleConfig` (`VehicleConfig.py`) | class keeps its name, file is `VehicleFunctions.py` ✓ |
| `Vehicle/MainConfigs/` (the car factories) | `Vehicle/VehicleConfigs/` ✓ |
| `SkidPadConfig` (the chassis parameters) | parameters of `Chassis` (`chassisFunctions.py`); the skidpad car is a `Chassis` too ✓ |
| `SkidPadConfig.getStartStateOnCircle`, `limits` | `start_state_on_circle(chassis, ...)` and `limits=` in the skidpad runners ✓ |
| `update(...)`, `updateCurrentControl(...)` | `step(..., dt_s)` (✓ car, motor, inverter) |
| `car.update(apps, ...)`, `car.advance(duration_s, ...)` | `car.step(dt_s=..., apps_percent=..., ...)` ✓ |
| `car.getMotorSpeed_radps()`, `getControlPeriod_s()`, `getMass_kg()`, `getDrivelineInertia_kgm2()`, `getWheelCount()` | `motor_speed_radps()`, and attributes `control_period_s`, `mass_kg`, `driveline_inertia_kgm2`, `wheel_count` ✓ |
| `car.getTorqueFeedback_Nm()`, `car.torque_feedback_Nm` | `[motor.torque_Nm for motor in car.motors]` ✓ |
| `car.getInverterDcCurrents_A()` | `[inverter.dc_current_A for inverter in car.inverters]` ✓ |
| `car.last_current_request_A`, `car.num_motors` | `car.current_commands_A`, `car.motor_count` ✓ |
| `VehicleConfig(vehicle_mass_kg=..., axel=..., driver=..., num_motors=...)` | `VehicleConfig(mass_without_battery_kg=..., ...)`, no axel/driver, count from `motors` ✓ |
| shared `SR18` object | `create_sr18()` ✓ |
| `getTorqueFeedback_Nm()`, `getSpeed_mps()`, ... | attributes `torque_Nm`, `speed_mps`, ... |
| `isShutdown()`, `isAtGripLimit()` | attributes `is_shutdown`, `is_at_grip_limit` |
| `calculateForces(Fz, k, a)` | `forces(normal_load_N=..., slip_ratio=..., slip_angle_rad=..., dt_s=...)` |
| `find_iq_desired(torque)` | `q_current_for_torque_A(torque_Nm)` ✓ |
| `car.average_copper_loss_W` | `motor.copper_loss_W` (a flow on each motor) ✓ |
| `car.average_dc_current_A` | `inverter.dc_current_A` (a flow on each inverter) ✓ |
| `battery.soc` | `battery.soc_fraction` |
