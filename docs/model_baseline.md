# Model baseline and integration boundary

The public model constructors are `Vehicle.create_sr18()` and
`Vehicle.create_skidpad()`. They build independent state from explicit configs.
`create_sr18()` returns a `VehicleConfig` (`Vehicle/VehicleFunctions.py`); there is no
shared `SR18` object any more. The older `SR18_skidpad` object remains for
existing callers until the planar car's migration, but new runs should use
factories.

## Electrical model

`create_sr18()` returns four independent AMK motors and VESC inverters sharing
one battery. Commands are signed peak MOTOR current in A, ordered FL/FR/RL/RR.
A scalar broadcasts; a sequence gives four values. Convert VCU mA
to A once at the adapter boundary. The battery receives the sum of actual
averaged inverter DC currents, not motor phase currents.

The convenience `torque_request_Nm` input converts motor-shaft torque to iq at
id=0 before inverter limits; field weakening can change the resulting torque.
Give one of the two; if both are given, the current request is used.

The default inverter current loop runs at 26 kHz. A 10 ms VCU tick contains
260 inverter periods; motor substeps fill those periods exactly. Each inverter
samples a period's currents at its end and sets the next period's voltages, so a
command reaches the motor one period (38 µs) later, as on the VESC. The stand-in
pedal controller is bypassed when external commands are supplied.

The chassis (`Vehicle/Chassis/chassisFunctions.py`, built by
`Chassis/Configs/sr18Chassis.py`) is the four-corner planar plant: each motor
drives its own wheel and turns at that wheel's speed, so different corner
commands make yaw. It adds per-wheel friction brakes blended with each wheel's
regen, and steps with one explicit Euler step per 38 µs period. Its numbers are
the electrical car's (337.6 kg: 204.1 car + 63.5 pack + 70 driver; 50.9% rear, Dugoff tire, drag 1.2 m², no
downforce), with track widths, yaw inertia and the left/right load split taken
from the planar car.

## Planar model

`create_skidpad()` returns a double-track torque-input plant with four wheel
rotational states, longitudinal/lateral body velocity, yaw, heading and X/Y.
It includes tire forces, quasi-static load transfer, aero and Ackermann steering.
`Vehicle.Simulation.skidpad.runSkidpad` is the packaged research runner.

The skidpad car runs the same equations with RK4 at 0.5 ms and wheel torques
as inputs, without the electrical drives, battery or brakes; the electrical car
above couples those to the same plant. Its Python rear-TV controller is a
research comparison, not the actual VCU. The two cars' parameter sets still
differ (277.6 kg, R20 tire and aero here), and the SRE-VCU adapter is open.

## Selected implementations

- Electrical car: `Vehicle.Tire.TireConfig` Dugoff tire and `vesc_sr_inverter`.
- Planar car: explicitly selected R20 Pacejka tire and planar chassis.
- Both cars: chassis equations in `Vehicle.Chassis.chassisFunctions`; the
  electrical car wraps them in the stateful `Chassis` class.
- Steering: one implementation in `Vehicle.Steering.SteeringConfig`; the older
  chassis import is only a compatibility alias.
- BMS: `BMSConfig` provides sampled, latched protection for the electrical car;
  `BMSModel` is a cell-measurement/flag adapter, not another car model.
- Simulation runtime lives in `Vehicle/Simulation`, never in `tests/`.
- Independent study frameworks and retired code live under `research/` and are
  excluded from the installed package and default test discovery.

## Assumptions requiring validation

Model values retain their original source choices. The planar profile uses
277.6 kg including driver, 1.530 m wheelbase, 1.219/1.194 m tracks and 0.2032 m
wheel radius. The electrical profile retains separate placeholder geometry and
mass accounting. These profiles are not interchangeable parameter sets.

Motor heat capacity, fixed coolant temperature, inverter efficiency, VESC Tool
settings, tire track-grip scale, some geometry and controller gains still need
measurement or approval. Motor thermals include copper heating and a fixed
coolant sink; core losses, coupled coolant and thermal shutdown are absent.

The lift-off regression separately checks zero requested current at lift,
less than 0.1 Nm residual motor torque after 50 ms, and body coasting after
300 ms of stored wheel-energy release. These are model criteria, not a target
VCU safety-response deadline.

Use `python -m pytest -q` for all regression checks. Source provenance is in
[model_sources.json](model_sources.json); historical consolidation results are
kept under [history](history/consolidation_validation.md). Passing simulations
alone does not establish target timing, hardware accuracy or on-car performance.
