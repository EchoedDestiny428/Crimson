# 4253Z Code 6-7: Crimson

Robot code for 4253Z, built on PROS 4.2.3 and LemLib 0.5.6. Everyone must build with kernel 4.2.3; `agent.md` explains
why and lists the code conventions.

## What it does

- **Drivetrain:** LemLib odometry (two tracking wheels and the IMU) in a field frame shared with the camera and the
  PointWeaver path editor. It adds goal resets (push against a goal, then reset the pose from it), pushes into walls and
  loaders, and donuts (pivoting on a goal held in the robot's hole). Driver control is plain arcade.
- **Elevator:** a string lift and a chain-bar arm, each run by a PID with an eased setpoint, plus a pneumatic claw.
  - Driver control has stages L1-L7 on alliance, neutral and center goals, live preset tuning (hold R1+R2), carry and
    clamp lifts, and an overheating warning on the controller.
  - Autons aim at fixed poses, with two-move swings, the preload slam and timed scoring steps.
- **Side toggles:** two 5.5 W motors, held on Y in driver control, flicked at the start of an auton.
- **Camera localizer:** an AI Vision sensor reads the field's AprilTags; a solver and a Kalman filter keep a pose
  estimate that slowly feeds odometry (very little in practice), and the brain screen shows both.
- **Telemetry:** a CSV logger samples every motor and the robot's state every 10 ms to the SD card, one file per run.
  `tools/pull-logs.ps1` collects the files over USB (press Left on the controller to dump them).

## Layout

- `include/config/`: every tuning number outside the autons. The stage presets (driver control and autons) are in
  `config/presets.hpp`.
- `src/subsystems/elevator/`: `elevator` (the public API), `driver`, `lift`, `arm`.
- `src/autons/`: the selector, the shared steps in `mechanism`, the 15 s match auton (`match/`), skills (`skills/`) and
  the donut bench.
- `src/motion/chassis.cpp`: the field-frame chassis.
- `src/vision/`, `src/telemetry/`, `src/display/`: the camera, the logger, and the brain screen and controller readout.
- `src/control/smart_motor.cpp`: the motor controller the lift and arm run on.

## Building

```powershell
pros make
```

Or, with the PROS toolchain on PATH, `make -j8`. Upload with the normal PROS workflow, after checking `agent.md`'s
kernel note.
