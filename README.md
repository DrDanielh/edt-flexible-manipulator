# Embedded digital twin-based control of an electro-hydraulic flexible manipulator

Control program for the crane testbed in the Norwegian Motion Laboratory at the University
of Agder. It accompanies the manuscript

> D. Hagen, "Embedded Digital Twin-Based Control of an Electro-Hydraulic Flexible
> Manipulator," manuscript under review, 2027.

The program is Structured Text (IEC 61131-3) for Beckhoff TwinCAT 3. It runs in one task
of 1 ms on the industrial controller of the crane and holds the motion reference, the
benchmark controller, a simulation-only twin, and the embedded digital twin (EDT) with its
model, its sensor fusion and its control terms. All of it is written by hand, without code
generation.

**Status.** The source is the build of the second test day of the paper (22 December 2026).
The runs of the first test day were made with the build before it, which computes the same
estimates and differs only in its computing time.

## Read this first

This program moves a hydraulic crane with a payload of up to 319 kg. It is written for one
machine: its geometry, sensors, drive and limits. It is published so that the method of the
paper can be read, checked and reused. It is **not** a product and comes with **no
warranty** (see `LICENSE`). Do not run it on other hardware without going through every
limit, enable and scaling yourself.

## What is in the repository

```
PLC/
  MAIN.TcPOU            the one program of the task: P_Inputs, P_GreenCrane, P_Tracker
  Crane/                the crane program and the benchmark controller
  EDT/                  the embedded digital twin: model, estimator, control terms
  IO/                   inputs, outputs and the scaling of the sensor signals
  Drive/                the servo drive as a motion-control axis
  Tracker/              the laser tracker (recorded for validation, never used for control)
  PLC.plcproj           the PLC project (list of files, libraries, task)
```

Not in the repository: the TwinCAT project file with the configuration of the EtherCAT
terminals, the drive and the licences of our controller, the recordings of the
experiments, and the MATLAB prototypes of the estimator and the controller.

## The program in one cycle

`Crane/P_GreenCrane` is the crane program. Every millisecond it calls, in this order:

| Block | What it does |
|---|---|
| `FB_ModeLogic` | Control box: mode switch (Off, Manual, Auto), green and red button, lights. Decides whether a run is active and latches a stop. |
| `I_Crane.Read` | The measurements of the crane in SI units. `FB_RealCrane` is the crane in the laboratory, `FB_VirtualCrane` a plant model behind the same interface. |
| `FB_MotionReference` | Piston position and velocity reference of an automatic run: wait, initialisation, lift, hold, lowering. |
| `FB_EmbeddedDigitalTwin` | Boom and payload estimator, hydraulic sub-model, and the control terms for compensation and damping. With `FB_TwinFeedforward` it forms the EDT (see below). |
| `FB_SimFeedforward` | The simulation-only twin: the plant model with its own benchmark controller, without measurement correction. Its command is the feedforward of configuration B. |
| `FB_TwinFeedforward` | The feedforward of the EDT at the corners of the velocity profile, from tables of the boom model and the payload estimate. |
| `FB_CraneController` | The speed command of the pump from the selected terms, and the limits. |
| `I_Crane.Write` | Speed command to the drive, load-holding valves. |

The benchmark controller is three blocks: `FB_VelocityFeedforward`, `FB_PositionPI` and
`FB_PressureFeedback` (active damping by feedback of the high-pass filtered load pressure).
The speed command is `u = uFF + uPI - uD`.

## Configurations

`E_ControlCase` and three switches of `P_GreenCrane` select which terms form the command.
They are taken over only while the mode switch is at Off.

| Selection | Feedforward | Reference of the PI controller | Damping |
|---|---|---|---|
| `A0` | reference velocity | piston reference, PI gains reduced to a tenth | none |
| `A` (benchmark) | reference velocity | piston reference | load-pressure feedback |
| `B` | command of the simulation-only twin | piston reference | load-pressure feedback |
| `C` | as `A` | as `A` | as `A`, the EDT only observes |
| `D` | reference velocity | piston reference raised by the estimated deflection | load-pressure feedback |
| `bTwinDamping` | | | from the estimated deflection instead of the load pressure |
| `bTwinFeedforward` | adds the feedforward from the twin's model | adds a lead to the reference | removes the part the reference acceleration explains |
| `bTwinPumpPressures` | the EDT reads the pressure pair at the pump instead of the pair at the cylinder | | |

The names of the paper: "A, EDT damping" is `A` with `bTwinDamping`. "A, EDT feedforward"
is `A` with `bTwinFeedforward`. "D, EDT feedforward" is `D` with `bTwinFeedforward`.
Configuration E is `D` with `bTwinDamping` and `bTwinFeedforward`.

## The embedded digital twin

The EDT is the set of blocks in `EDT/`. `Crane/FB_EmbeddedDigitalTwin` calls the first four:

- `FB_BoomModel`: the flexible boom as three rigid segments with torsional springs and
  dampers, driven by the cylinder force from the measured pressures. Integrated with 20
  explicit steps of 50 µs per cycle. Parameters in `ST_CraneParam`.
- `FB_BoomPayloadEstimator`: extended Kalman filter on that model. States: three segment
  angles, their rates, a force disturbance and the payload. Measurement: the piston
  position. A rule of motion decides whether the payload or the force disturbance is
  corrected. The block reports whether its output is valid and is restarted when the piston
  signal jumps.
- `FB_HydSubModel`: piston-side pressure, flow and leakage. Recorded, not used for control.
- `FB_TwinControlAddOn`: the deflection compensation (correction of the piston reference)
  and the damping term from the estimated deflection.
- `FB_TwinFeedforward`: tables of the model's coefficients over the piston position and
  the payload, and the three feedforward terms computed from them. This block is called by
  `P_GreenCrane` beside `FB_EmbeddedDigitalTwin`, with the payload estimate of the twin.

If the EDT reports that it is not valid, the controller falls back to the benchmark. The
payload estimate is held while the load-holding valves are closed and for 6 s after they
open, because the piston drops when they open and the pressures say little about the
payload before.

### Parameters of the estimator

The values in `FB_BoomPayloadEstimator` and `ST_CraneParam`, as used in the experiments of
the paper. They were set in simulation and not tuned on the crane.

| Quantity | Value |
|---|---|
| Steps of the boom model per 1 ms cycle (`nSub`) | 20 of 50 µs |
| Measurement noise of the piston position (`fR`) | (0.1 mm)² |
| Process noise of the three angles and their rates (`aQDiag`) | 1e-14 rad² and 1e-8 (rad/s)² per call |
| Process noise of the force disturbance at rest (`fQF`) | 1 N² per call |
| Process noise of the payload while moving (`fQM`) | 4e-4 kg² per call |
| Start standard deviations (`aP0Diag`) | 0.1 rad, 0.1 rad/s, 500 N, 150 kg |
| Piston speed above which the payload adapts (`fVAdapt`) | 5 mm/s |
| Window of the measured piston travel that decides "moving" (`nMotionWindow`) | 0.1 s |
| Decay time of the force disturbance while moving (`fTauF`) | 0.3 s |
| Stiction prior of the force disturbance at rest (`fSStick`) | 1 kN standard deviation |
| The payload also adapts at rest while its standard deviation is above (`fMCoarse`) | 20 kg |
| Damping ratio of the joints in the estimator's model (`fDR`) | 0.1 (plant model: 0.001) |

A ninth state, a scale on the friction law, is in the source and was not used
(`bLearnFriction` FALSE).

### Settings of the experiments in the paper

Six values were written at run time before the reported runs. Their values in the source
are those of the earlier experiments, so a fresh download does not start with them.

| Variable | Source | Paper |
|---|---|---|
| `fbTwin.stParam.fE` (modulus of the boom model) | 2.31e11 Pa | 1.1e11 Pa (calibration factor 2.1) |
| `fbTwin.fbAddOn.fSagScale` (factor on the compensation) | 2.1 | 1.0 |
| `fbTwin.fbAddOn.fGDamp` (gain of the EDT damping) | 20000 | 9500, and 16400 as the gain that matches the benchmark |
| `fbTwin.fbBoom.fMuF` (friction as a share of the cylinder force) | 0.0 | 0.0255 |
| `fbTwin.fbBoom.bMotionFromMeasurement` | FALSE | TRUE |
| `fbController.bCorrInInit` (compensation brought in before the motion) | FALSE | TRUE |

Do not combine the modulus of 1.1e11 Pa with a factor of 2.1 on the compensation: the
deflection is then corrected twice.

## Signals

All inputs are scaled in `IO/P_Inputs` and collected in `G_Sensors`. `I_Crane` hands them
to the program as `ST_CraneMeasurement`.

| Signal | Source | Scaling and notes |
|---|---|---|
| Piston position | analog input (EL3068) | `FB_PositionInputScaling`: linear scaling, then a polynomial of degree four, because the sensor is not linear over the stroke (up to 17 mm). The terminal averages over 20 ms (50 Hz filter), so the signal is about 10 ms old. |
| Cylinder pressures `pA`, `pB` (400 bar pair at the cylinder ports) | analog input (EL3068) | `FB_PressureInputScaling`. Same filter as the piston position. |
| Pressures `P1` to `P11` and temperatures `T1` to `T11` in the valve block, at the pump ports and at the accumulator | Rexroth S20 analog inputs | `FB_PressureInputScaling`, `FB_TemperatureInputScalingPt100`. `P4` and `P5` are the pump ports. |
| Pump speed | servo drive (motion-control axis, `Drive/`) | reported by the drive, with a plausibility check in `FB_RealCrane`. |
| Joystick | analog input (EL3068) | Manual mode only: it sets the pump speed directly. |
| Mode switch, green and red button | digital inputs (EL1008) | The inputs count as valid only while the terminal is operational and its working counter is good. |
| Reflector position | Leica AT960 laser tracker, real-time output over EtherCAT | `Tracker/`. Recorded for validation. It is never an input to the EDT or to the controller. |

Outputs: the speed command to the drive, the output that opens the load-holding valves, and
the two lights of the control box.

## An automatic run

1. With the mode switch at Auto, a press of the green button starts a run. The drive is
   enabled, and the load-holding valves are open while the button is held.
2. For 5 s the command is zero. The pressure feedback acts from 2 s.
3. Initialisation: the reference goes from the measured piston position to the start
   position at 5 mm/s and stands there for 10 s. In this phase the terms of `A0` are used
   with the command limited to 250 rpm, whatever is selected.
4. Lift, hold of 10 s, lowering, each move with a trapezoidal velocity profile
   (`ST_TrapezoidSettings`).

Releasing the button pauses a run. Mode Off ends it.

## Limits

They are kept outside the benchmark blocks and the EDT, in `FB_CraneController` and
`FB_RealCrane`.

- Speed command: 2800 rpm. Twin damping term: 300 rpm. Feedforward from the twin: 300 rpm
  on its pulse and on the part it removes from the pressure feedback, 1 mm on its lead.
- No extension command above 499.5 mm of stroke and no retraction command below 0.5 mm.
- A position error above 20 mm (10 mm when the motion is released) stops the run and
  latches, like the red button.

### Known limitation of the start logic

The load-holding valves open with the green button, and the drive is enabled by the mode
switch. If the enable is interrupted for a few milliseconds and the button is pressed again
at once, the program starts a new run and opens the valves in the same cycle, while the
drive may not hold yet. The load can then turn the pump backwards and lower the boom. The
program has no interlock for this case. Before the code is used on a machine, open the
valves only when the drive reports that it holds, and let a run start only after the enable
has been present for some time.

## Running it without the crane

`P_GreenCrane.bVirtualCrane` (taken over at Off) puts `FB_VirtualCrane` behind `I_Crane`:
the plant model `FB_PlantModel` (boom, cylinder and drive, twelve states) takes the speed
command and gives the measurements. Reference, EDT and controller are the same code as on
the crane. The inputs of the control box are then written by hand or over ADS. On the
virtual crane the plant is the model itself, so set `fbTwin.fbAddOn.fSagScale` to 1.0
before a run of `D`, or the deflection is corrected twice.

## Using the code

The code was written with TwinCAT 3.1, engineering version 3.1.4026.29. It runs on a
Beckhoff CX2033 with TwinCAT/BSD and the runtime 4026.17. It needs the
libraries named in
`PLC/PLC.plcproj` (`Tc2_Standard`, `Tc2_System`, `Tc2_MC2`, `Tc2_MC2_Drive`, `Tc2_Drive`,
`Tc2_EtherCAT`, `Tc3_Module` and the visualisation libraries). To build it, create a TwinCAT project, add `PLC/PLC.plcproj`
as an existing PLC project and give it one task of 1 ms. For the virtual crane no hardware
has to be configured. For a real machine the inputs and outputs in `IO/` have to be linked
to your own terminals, and the drive to your own axis.

## Citation

The paper is under review. Until it is published, please cite this repository:

```bibtex
@misc{hagen2026edtcode,
  author       = {Hagen, Daniel},
  title        = {Control program for embedded digital twin-based control of an
                  electro-hydraulic flexible manipulator},
  year         = {2026},
  howpublished = {\url{https://github.com/DrDanielh/edt-flexible-manipulator}}
}
```

The reference to the paper is added here when it is published. A persistent archive of the
code together with the recordings of the reported experiments is planned for the final
version of the paper.

## Licence and contact

See `LICENSE`. Daniel Hagen, Department of Engineering Sciences, University of Agder,
Grimstad, Norway.
