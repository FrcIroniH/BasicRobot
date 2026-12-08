# Roadmap

How this codebase is set up for AI-assisted work (Claude Code), what the team has decided, and what
to do next. Started 2026-12-08 on the `Claudified` branch. Update it as items land.

Deferred bugs and cleanups live in [`KNOWN_ISSUES.md`](KNOWN_ISSUES.md).

## The strategy

An AI contributor can only change code safely when it can check its own work. Before this branch,
nothing here could be checked off the robot: the project did not compile, simulation started in
log-replay mode, and there were no tests. The plan is:

1. **Make every change checkable without hardware.** Green build, runnable simulation, tests that
   boot the real `RobotContainer` and drive it. *(done, see below)*
2. **Write down what isn't in the code**: commands, architecture, conventions, traps. That's
   [`CLAUDE.md`](../CLAUDE.md), which Claude Code loads at the start of every session. *(done)*
3. **Protect the main branch automatically.** CI builds and tests every push and PR. *(done)*
4. **Grow the test net alongside each change.** Every fix or feature adds the test that would have
   caught it, so the next change starts from more checks.
5. **Keep a person in the loop for hardware.** Tests and sim can't verify CAN ids, offsets, motor
   directions, camera mounts or driver feel. Those changes get flagged for testing on the robot and
   are never deployed by an AI (`./gradlew deploy` is denied in `.claude/settings.json`).

## Team decisions (2026-12-08)

- **BasicRobot is season-agnostic.** No game-specific code here: no game field constants, game
  autos or game named commands. Each season builds on top of it.
- **Hardware:** each swerve module is one Kraken X60 drive (TalonFX) and a NEO steer on a SPARK MAX,
  with a CANcoder. The steer may change to a Kraken soon; see "Planned: steer motor swap" in
  `KNOWN_ISSUES.md`.
- **PathPlanner:** exactly one path and one auto, both called "Do Nothing".
- **No code formatter.** Spotless stays as it is (unused imports and whitespace only).
- **Dead code goes,** except drivebase PID and SysId code (`DriveBaseConstants.DrivePID`,
  `DriveBaseSYSID`, the calibration and SysId commands, and the PathPlanner PID override helpers).

## Done on `Claudified`

| Change | Why it matters |
|---|---|
| Removed references to the deleted Shooter, Kicker, Intake, Funnel, `Shoot` and `Feeder` | The project didn't compile (52 errors). |
| `Robot` replays logs only when `ROBOT_TYPE == REPLAY` | Off-robot startup always asked for a replay log, so physics sim never ran. |
| JUnit tests: `RobotSimTest`, `DriveBaseConstantsTest`, `PIDFGainsTest`, `PathPlannerFilesTest` (19 tests) | The whole robot boots in sim, drives forward, left and counter-clockwise correctly on both alliances, and runs the default auto; module order and PathPlanner settings are locked down. |
| Fixed `PIDFGains.equals` (ignored kP, compared kD to itself) | Live PID tuning never pushed kP changes to TalonFX controllers. |
| Fixed `Vision` rejection-reason logging | `String.concat` results were discarded; the log field was always empty. |
| Fixed `end*Calibration` calling `startPIDTuning` | Ending calibration restarted tuning instead of stopping it. |
| `CLAUDE.md`, this roadmap, `KNOWN_ISSUES.md`, CI workflow, `.claude/settings.json`, executable `gradlew` | Onboarding and guard rails for every future session. |
| Removed 2026-game code: `HubTracker`, hub/alliance-zone helpers, `Constants.FieldConstants`, `TrenchLocations`, trench paths, `AimDriving`, season widgets in the Elastic and AdvantageScope layouts | BasicRobot is season-agnostic. The AprilTag layout now loads WPILib's `kDefaultField`. |
| Removed dead code: unused `DriveBase` helpers, `SwerveModuleIO.configDutyCycleEncoder`, `ContinuousConditionalCommand`, the never-deployed `src/deploy/` folder, unused imports | Less to read and keep working. Drive PID and SysId code kept on purpose. |
| Added `pathplanner/settings.json` and the "Do Nothing" path and auto; drive modelled as 1 × Kraken X60 everywhere | PathPlanner loads real settings instead of printing `FileNotFoundException`, and the auto chooser's default is a real PathPlanner auto. The code fallback had modelled 2 × Falcon 500. |
| `RobotContainer` is an instance owned by `Robot`, not static globals | Dependencies are explicit; tests reach the robot through one object. |
| `Robot.isRedAlliance` refreshes every loop | It was only read at startup (before the Driver Station usually sends the alliance) and in `autonomousInit`. On red, teleop without auto first (practice, or after a mid-match code restart) had field-relative driving rotated 180°. **Check on the robot.** |

A note on `RobotContainer`: making it an instance doesn't let tests build a fresh robot per test,
because PathPlanner's `AutoBuilder`, the motor `Notifier`s, the `CommandScheduler` and the HAL are
process-wide. Tests still build one robot per test class.

## Next

1. **Check on the robot** what tests can't: red-alliance teleop now drives away from the red wall,
   and whether the robot yaws when it starts strafing (see `KNOWN_ISSUES.md`).
2. **Work through `KNOWN_ISSUES.md`,** one entry per commit, each with its test. Suggested order:
   `LocalADStarAK` registration, `PIDFGains` iZone default, sim current NaN, vision sim IO, build
   metadata, then the cleanups.
3. **Steer motor swap** when the team decides on the motor.

### More tests worth having

- Auto chooser: left/right mirroring returns the mirrored auto (`RobotContainer.getAuto`).
- `MinorAdjust` moves in the right field-relative direction on both alliances.
- `MarinersController` position wrapping and soft limits, using `MarinersSimMotor`.
- Slow mode (L1) lowers the top speed and restores it on release.
