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

- The lift (`subsystems::elevator::extension`) is strung so its encoder (`lift_cm`, `extension::height()`) counts how
  far the motors turned, not where the lift is. If something holds the lift up, such as a pin resting on a goal post,
  sending it to 0 only lets string out: the encoder reads 0 and the lift doesn't move.
- Spinning the motors further down does force the lift down. To push a pin down onto a post, drive the lift down
  until the motors stall, then hold. That's `autons::mech::slam_preload()`:
  `extension::set_manual(-kExtensionDownPower)` until it moves under 0.1 cm for 100 ms (1 s at most), then
  `extension::hold()`.
- After a slam, don't send the lift back to 0: the encoder can read below 0 there, so `lift_to(0)` would raise it.
- The slam has to finish before the claw opens. `slam_preload()` runs in the background, so the 15 s auton starts it
  as soon as the arm lands and does its second goal reset and donut meanwhile. `score()` waits for a running slam
  before it opens the claw, and the preload score (`kPreloadScore`) leaves the lift alone. The drive-to-stall slam was
  confirmed on the robot on 2026-12-04.
- Lift power: up 127; down is capped at 89 (`kExtensionDownPower`, 70%) everywhere. The driver's stage presets above
  L5's lift run at 75% going up.
