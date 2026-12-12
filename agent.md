# AI Agent Guidelines

> [!CAUTION]
> **EVERYONE MUST BUILD WITH PROS KERNEL 4.2.3 (this means you too, Roy).**
> All programs on a brain share one uploaded library, and it has to be the same build for everyone. If you upload
> with a different kernel (an old local PROS install, an old commit still on 4.2.2, `pros conductor` pulling something
> else), the CLI sees "Library onboard doesn't match!" and **deletes every other slot on the brain** as orphaned.
> This has wiped teammates' slots more than once.
>
> Before any upload:
> 1. Update your PROS CLI / VS Code extension, then pull. The kernel lives in the repo (`firmware/libpros.a`,
>    `include/pros/`, `project.pros` -> `"kernel"` `"version": "4.2.3"`); do not run `pros conductor apply` or
>    `upgrade` to change it on your own.
> 2. Check `include/pros/version.h` says `"4.2.3"`. If your branch says anything else, merge the kernel update in
>    before uploading.
> 3. Run `pros v5 ls-files` and see which slots are on the brain. If you're not sure your library matches, tell the
>    owners of the other slots first.
>
> Changing the kernel version is a team decision: announce it, update this file, and make sure every active branch
> moves at the same time.

The full repository reference (ports, subsystems, autons) is in `agent.md` on the `new-robot` branch.
Every push is checked by `.github/workflows/kernel-check.yml`, which fails if the kernel isn't 4.2.3.

## The lift's encoder can't see the lift

- The lift (`subsystems::elevator::lift`) is strung so its encoder (`lift_cm`, `lift::height_cm()`) counts how far
  the motors turned, not where the lift is. If something holds the lift up, such as a pin resting on a goal post,
  sending it to 0 only lets string out: the encoder reads 0 and the lift doesn't move.
- Spinning the motors further down does move the lift down, up to a point. Past it, the lowest the lift goes isn't
  controllable: the slam only happens because of slack, the lift dropping into the string let out under its own
  weight. Higher speeds don't change anything (the driver's L1 slam runs at 60%, `config::driver::kSlamPower`). Drive
  the lift down until the motors stall, then hold. That's
  `autons::mech::slam_preload()`:
  `elevator::set_lift_power(-config::elevator::lift::kDownPower)` until it moves under 0.1 cm for 100 ms (1 s at
  most), then `elevator::hold_lift()`.
- After a slam, don't send the lift back to 0: the encoder can read below 0 there, so `lift_to(0)` would raise it.
- The slam has to finish before the claw opens. `slam_preload()` runs in the background, so the 15 s auton starts it
  as soon as the arm lands and does its second goal reset and donut meanwhile. `score()` waits for a running slam
  before it opens the claw, and the preload score (`kPreloadScore`) leaves the lift alone. The drive-to-stall slam was
  confirmed on the robot on 2026-12-04.
- Lift power: up 127; down is capped at 89 (`config::elevator::lift::kDownPower`, 70%), except the driver's L1 slam
  (60%, `config::driver::kSlamPower`) and the re-zeros' force onto the bottom (127, `config::elevator::lift::kZeroPower`:
  the power-on zero, and B's last inch). The driver's stage moves run at full power going up: `to_stage()` is passed
  1.0, so the high-lift cap (`config::elevator::lift::kHighSlowAboveCm`) is off.

## Code layout and conventions (the `refactor` branch, 2026-12-11)

Where things live:
- `include/config/`: every tuning number that isn't an auton's own, one file per area: `ports`, `controls`, `presets`
  (the driver's stage table), `driver`, `elevator`, `drivetrain` and `vision`. Constants marked `// placeholder` still
  need tuning or measuring.
- `include/subsystems/elevator/elevator.hpp`: the one header autons, the HUD and main use for the elevator.
  `driver.cpp` is driver control. `lift` (cm) and `arm` (degrees) are only used inside the elevator.
  `control/smart_motor` is the motor controller both run on.
- `src/autons/`: `mechanism` is the shared auton steps, and `skills_steps` holds skills' helpers. The route files
  (`match/default_match.cpp`, `skills.cpp`) are PointWeaver's code plus hand-merged mechanism calls. Auton poses are
  what the lift and arm are told, fixed in the auton files, so retuning the driver presets doesn't move them.
- `devices.hpp` lists every device. `telemetry/robot_fields.cpp` lists every log column (names and order are what the
  log tools read).

Conventions:
- **Naming:** types `PascalCase`; functions, variables and namespaces `snake_case`; constants `kPascalCase` ending in
  their unit (`Ms`, `Cm`, `In`, `Deg`, `DegPerS`, `Power`); private members `snake_case_`. The words are stage, goal,
  preset, lift, arm and `Pose`. camelCase stays only where LemLib or PointWeaver need it: `crimson::Chassis`, the
  `DonutParams` and `GoalPoseParams` fields, and `telemetry::route` / `mark`.
- **Files:** each header pairs with its .cpp and the namespace follows the path; a .cpp has one anonymous namespace at
  the top (constants, then state, then helpers). Every controller binding is named in `config/controls.hpp`.
- **Subsystems:** free functions with their state in the .cpp: `init()`, plus `update()` (one non-blocking tick, the
  only code that reads the controller) and `stop()` for driver control. Only a subsystem's own code drives its motors.
  Modes go with the command (a lift move's power cap), not into global switches.
- **Comments:** only on the lines above a function or declaration, never inside a function body or at the end of a
  line (except `// placeholder`). Each function has one `/** */` at its definition; header declarations stay bare.
  Say what and why, keep the measurement behind a number, and leave change history to git. The autons are stricter:
  `mechanism.cpp` and `skills_steps.cpp` have one `/** */` per function and nothing else, and the route files keep
  only PointWeaver's generated comments.
- **Numbers:** a tuning number goes in `config/` unless it belongs to an auton; millisecond constants are
  `std::uint32_t`; `util::kCmPerIn` / `util::in_to_cm()` instead of 2.54; no magic numbers inside functions.
- **Formatting:** run the repo's `.clang-format` on everything except the two route files.
