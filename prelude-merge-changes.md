# prelude-merge: what changed

Branch `prelude-merge` (also what `origin/new-robot` points at, see the warning at the end). It starts from Zach's
`prelude-to-chaos` and adds the work below. Last updated 2026-12-01.

## 1. Merge of `prelude-to-chaos` into `new-robot` (4c48f0b)

Zach's shared mechanism code wins, because his autons depend on it:

- **Donut:** his PD donut (`kP` / `kD`), stall rescue (`stallInner`), exit hold (`exitHold`), `minInner`, and re-anchor
  on by default.
- **Chassis:** `pushUntilStopped`, and `setPoseFromGoal` with `holdPower` / `pushPower`.
- **Arm and macros:** back stop (`on_back_stop`, `aim_back_stop`), carry lift after a grab (`kCarryLiftCm` 10 cm for
  the driver, `kAutonCarryLiftCm` 5 cm for autons), and his `macros.cpp` / `macros.hpp`.
- **Stage setpoints:** his values. L1 {3.0 cm, 312°}, L2 {20.0 cm, 312°}, home 30°.
- **Autons:** his "Default" (the 5-pin match auton, `src/autons/match/default_match.cpp`) and the donut bench. The
  default auton is now **"Default"**.

Kept from `new-robot`:

- `moveClawTo` / `moveBackTo` / `curve` / `curveReverse` in the chassis.
- The chaos planner. Its macro helpers were ported back onto Zach's macros: `solve`, `reach`, `approach`,
  `travel_seconds`, `claw_offset_in`, `aim_staged`, and the `kArm*` ranges.
- Roy's preset tuning (hold R1 + R2: Up/Down change the lift, right stick changes the chain bar, the controller shows
  "SET").
- The full `agent.md`.
- RedSnacky, Snacky, ShortStage1, LoopTest and Skills in the selector.

Two carry-lift systems run side by side now: `new-robot`'s claw clamp lift (9 cm after 200 ms) and Zach's macros carry
(10 cm after 500 ms at home).

## 2. "Default mirror" (5ab40c0)

Zach's 5-pin auton mirrored across the field diagonal y = x, for the red goal 3 side. It's `run_mirror()` in
`default_match.cpp`, listed as "Default mirror" in the selector.

- **Transform:** (x, y) → (y, x), heading → −90° − heading.
- **Where it runs:** red goal 3 (96, 120), neutral goal (48, 120), wall pins (96, 141.8) and (48, 141.8).
- **Start:** (72, 135.4), facing 180°.
- **Zach's aim corrections** stay on the same side of the robot instead of flipping with the mirror: cup pins and wall
  pins 1 in to the robot's left, the neutral goal 2.5 in to the robot's right.
- Keeps his 1 s delay at the start.

## 3. Skills: Zach's route with his match-auton mechanisms

Zach's 55 s route from `prelude-to-chaos`: start, 3 left loops, transition, 2 right loops, ending. Mechanisms added
in `default_match.cpp`'s style, with the PointWeaver wait placeholders replaced (5ab40c0, 96d454b):

- **Stacks:**

  | Goal | Order |
  |---|---|
  | Neutral (120, 48) | Preload, wall pin, then 3 loader loops: L1–L5 at neutral height |
  | Red goal 2 (120, 96) | Loader pin, wall pin, cup pin (120, 120), then 2 loader loops: L1–L5 |
  | Centre (72, 72) | Loader pin, then pins (96, 96), (48, 48), (24, 24): L1–L4 at centre height |

- **Preload** (neutral goal): his hover → back stop → slam, one goal tier up. Hover at 14.5 cm, 25° short of the back
  stop; on the goal the chain bar goes onto the back stop (318.5°) and the lift slams to 7 cm. Claw opens, 400 ms,
  home.
- **Scores:** wait until the arm is still (under 10 rpm), release, 150 ms, then home with the lift held up until the
  arm is in front.
- **Before each pickup:** wait only until the claw is low (chain bar under 45°).
- **Free pins:** `grab_near`, which drops the lift within 6 in and grabs within 1 in. Aimed 1 in to the robot's left.
  100 ms bite before the arm swings after the cup pin.
- **Wall pins:** chain bar at 29°, minimum speed 100 into the wall, push at 100 for up to 400 ms, then the 150 ms
  grip. Aimed 1 in to the robot's left.
- **Loaders:** push in at 45, then the 150 ms grip and the 5 cm carry lift.
- **Donuts:** his PD (kP 40 / kD 240, ends 4° early, stall rescue 100), with an 80 ms exit hold before the wall pins.
  1450 ms each, and 2400 ms for the 135° one.
- **Goal resets:** hold into the goal at 40. Re-seat before the first donut.
- **Neutral back-ins:** fast part capped at 100.
- **Cup pin → goal back-in:** full speed (was capped at 65).

Tweaks since then:

| Commit | Change |
|---|---|
| 0080832 | Preload back-in 15 faster: fast part 115 (was 100), slow part 55 (was 40) |
| 96814da | Loader loads +1 in Y: (135.3, 13.75) and (135.3, 133) |
| 5ba4d7c | Loader loads another +2 in Y: (135.3, 15.75) and (135.3, 135). Left and right loops wait 200 ms after starting to back off the loader before the arm moves |

**Not committed yet** (in the working tree, not on the brain):

- The 4 loader loads use `moveClawTo` instead of `moveToPose` (LemLib's curved approach). The claw goes to (141.6,
  15.75) on the left loader and (141.6, 135) on the right.
- The drive out of the first donut goes to (120, 24) instead of (118.5, 13).
- From (120, 24) the left loader is about 21° off square, so `moveClawTo` comes in at that angle. The loop entries are
  10–13° off.

## 4. Brain

| Slot | Program | Library |
|---|---|---|
| 1 | Someone's program from 2026-12-01 11:40, untouched | U102 |
| 2 | empty | — |
| 3 | Skills, 14:44 build (5ba4d7c), starts on Skills by default | `Uukgq…` |
| 4 | empty | — |

- **Slots 2 and 3 were wiped** by a failed upload at about 14:20 on 2026-12-01. This branch's `project.pros` maps to
  the library name `Uukgq…`, and that library had different bytes, so the CLI deleted the two programs that used it
  as "orphaned". The lost programs were from 11-30 14:04 (slot 2) and 11-30 17:35 (slot 3, probably Zach's 5-pin).
- **The Skills slot is built with `kDefaultRoutine = "Skills"`.** That change is only made for the upload and never
  committed: the code on the branch defaults to "Default".

## Warning: `origin/new-robot`

A pull-then-push on 2026-12-01 fast-forwarded `origin/new-robot` from Roy's 70996a2 to 5ab40c0 (the merge and the
mirror). Moving it back would mean a force-push to a shared branch, so it hasn't been done.
