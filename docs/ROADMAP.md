# Roadmap

How this codebase is set up for AI-assisted work (Claude Code), and what to improve next, in
priority order. Written 2026-12-08 on the `Claudified` branch. Update it as items land.

## The strategy

An AI contributor can only change code safely when it can check its own work. Before this branch,
nothing here could be checked off the robot: the project did not compile, simulation started in
log-replay mode, and there were no tests. The plan is:

1. **Make every change checkable without hardware.** Green build, runnable simulation, tests that
   boot the real `RobotContainer` and drive it. *(done, see below)*
2. **Write down what isn't in the code**: commands, architecture, conventions, traps. That's
   [`CLAUDE.md`](../CLAUDE.md), which Claude Code loads at the start of every session. *(done)*
3. **Protect the main branch automatically.** CI builds and tests every push and PR. *(done; runs
   once pushed)*
4. **Grow the test net alongside each change.** Every fix or feature adds the test that would have
   caught it, so the next change starts from more checks.
5. **Keep a person in the loop for hardware.** Tests and sim can't verify CAN ids, offsets, motor
   directions, camera mounts or driver feel. Those changes get flagged for testing on the robot and
   are never deployed by an AI (`./gradlew deploy` is denied in `.claude/settings.json`).

## Done on `Claudified`

| Change | Why it matters |
|---|---|
| Removed references to the deleted Shooter, Kicker, Intake, Funnel and `Shoot` (and `Feeder`) | The project didn't compile (52 errors). Drive-only bindings kept: R1 aim-while-driving, L1 slow mode. |
| `Robot` replays logs only when `ROBOT_TYPE == REPLAY` | Off-robot startup always asked for a replay log, so physics sim never ran. |
| JUnit tests: `RobotSimTest`, `DriveBaseConstantsTest`, `PIDFGainsTest` (13 tests) | The whole robot boots in sim and drives forward, left and counter-clockwise correctly; module ordering is locked down. |
| Fixed `PIDFGains.equals` (ignored kP, compared kD to itself) | Live PID tuning never pushed kP changes to TalonFX controllers. |
| Fixed `Vision` rejection-reason logging | `String.concat` results were discarded; the log field was always empty. |
| Fixed `end*Calibration` calling `startPIDTuning` | Ending calibration restarted tuning instead of stopping it. |
| `CLAUDE.md`, this roadmap, CI workflow, `.claude/settings.json`, executable `gradlew` | Onboarding and guard rails for every future session. |

## Next, in priority order

### Needs a decision from the team first

1. **What is BasicRobot for?** If it's a season-agnostic template, the 2026-game code should go:
   `HubTracker`, hub/alliance-zone helpers and `updateElastic`/`updateLogging` hub fields in
   `RobotContainer`, `Constants.FieldConstants`, `Constants.TrenchLocations`, trench paths and
   `passTrench()` (unused), and the "aim to hub" named command. If it's the 2026 robot minus
   mechanisms, keep them. Claude shouldn't guess.
2. **Drive motor model.** `DevBotConstants.MODULE_CONFIG` (the PathPlanner fallback, used now that
   `settings.json` is gone) models each module as **2 × Falcon 500**; `SwerveModuleIOSIM` models
   **1 × Kraken X60**. Confirm the hardware, then make both match.
3. **PathPlanner assets.** Restore `src/main/deploy/pathplanner/settings.json` (and autos, if wanted)
   or accept code-only config. Delete the stray, never-deployed `src/deploy/` folder.
4. **Formatting.** `spotless` has `enforceCheck = false` and no formatter. Enabling one (e.g.
   palantir-java-format) and checking it in CI would end style drift, but the first run touches
   every file; do it when no other branches are open.

### Code health (Claude can do these; each comes with tests)

5. **Shared joystick shaping.** `DriveCommand` and `AimDriving` duplicate deadband, R2 speed scaling
   and red-alliance flipping. Extract a pure helper and unit-test it. `DriveCommand`'s static
   `MAX_*` fields (changed by `slowSpeed`/`fullSpeed`) become instance state.
6. **Register `LocalADStarAK`.** `frc.util.LocalADStarAK` exists but `Pathfinding.setPathfinder(...)`
   is never called, so on-the-fly pathfinding isn't deterministic in AdvantageKit replay.
7. **Vision sim IO.** Add a `VisionIOSim` using PhotonVision's `VisionSystemSim` so pose fusion and
   the rejection filters run in simulation and tests. Extract the filters in `Vision.periodic`
   (location, ambiguity, distance, std-devs) into pure functions and test them.
8. **`VisionIOPhoton.targetIDs`** is overwritten per result (only the last frame's tags are logged)
   and never cleared when no results arrive, so stale tag ids get logged.
9. **`RobotContainer` static globals → instance fields** passed into what needs them. Then tests can
   build fresh robots per test, and hidden coupling (`Robot` ↔ `RobotContainer` ↔ `DriveBase`) goes away.
10. **Dead code.** Unused: `DriveBaseConstants.DrivePID`, `DriveBase.findPath`/override helpers,
    `DriveBaseSYSID` (never constructed), `frc.util.ContinuousConditionalCommand` (its only user,
    `Feeder`, is gone). Either wire SysId up behind a test-mode controller or remove it.
11. **`MarinersSparkBase.setPIDFMotor` scales iZone like a gain** (`/ gearRatio / 12`). iZone is an
    error threshold, so it should be converted to motor units (`* gearRatio`), not divided by 12.
    Only affects SPARKs closing the loop on the motor; nothing does today. Fix with a test before
    any mechanism relies on it.
12. **`MarinersSimMotor.updateInputs`** divides by output voltage, so the logged sim current is
    NaN/∞ whenever the motor is idle.
13. **Build metadata.** `Logger.recordMetadata("ProjectName", "MyProject")` → real name, plus git
    SHA/branch/dirty and build date (the `gversion` Gradle plugin is the usual way), so every log
    says exactly which code produced it.

### Behaviour to investigate on the robot

14. **Yaw when strafing from rest.** In sim the robot yaws ~5° over 2 s when it starts strafing,
    because modules steer 0° → 90° at different rates (per-module steer gains differ). Check whether
    the real robot does the same; if so, consider heading-hold in `DriveCommand`.
15. **`HubTracker.getAutoWinner`** returns Red when there's no game message, though its Javadoc says
    empty. Only matters if the 2026 code stays (item 1).

### More tests worth having

- Auto chooser: left/right mirroring returns the mirrored auto (`RobotContainer.getAuto`).
- `MinorAdjust` and `AimDriving` move in the right field-relative direction on both alliances.
- `MarinersController` position wrapping and soft limits, using `MarinersSimMotor`.
- `HubTracker` shift boundaries (if kept).
