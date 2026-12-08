# BasicRobot

FRC team 8223 robot code: a swerve drivetrain + PhotonVision base, stripped down from the 2026
competition robot so it can be reused. WPILib 2026 (Java 17), command-based, AdvantageKit logging.
Vendor libs: Phoenix 6 (TalonFX, CANcoder, Pigeon2), REVLib (SPARK MAX), PathPlannerLib, photonlib.

Roadmap and known issues: [docs/ROADMAP.md](docs/ROADMAP.md).

## Commands

Gradle needs the WPILib JDK. The WPILib installer does not put it on PATH, so set `JAVA_HOME` first:

```bash
export JAVA_HOME="C:/Users/Public/wpilib/2026/jdk"   # Windows (Git Bash)
export JAVA_HOME="$HOME/wpilib/2026/jdk"             # macOS / Linux
```

| What | Command |
|---|---|
| Compile | `./gradlew compileJava --offline` |
| Unit + simulation tests | `./gradlew test --offline` |
| Full build (compile, test, jar) | `./gradlew build --offline` |
| Format (unused imports, whitespace) | `./gradlew spotlessApply` |
| Simulator with GUI | `./gradlew simulateJava` |

`--offline` works once the Gradle cache is warm and avoids slow network checks; drop it after
changing `vendordeps/`. Test reports: `build/reports/tests/test/index.html`; per-test stdout/stderr
in `build/test-results/test/*.xml`.

Headless boot check (the real `Robot` program in simulation, no GUI window):

```bash
./gradlew jar --offline && cd build/jni/release && timeout 25 "$JAVA_HOME/bin/java" -Djava.library.path=. -jar ../../libs/BasicRobot.jar
```

It should print `Robot program startup complete` and keep running until the timeout (exit 124).
Run `./gradlew test` once first so `build/jni/release` holds the native libraries.

**Never run `./gradlew deploy`.** It pushes code to a physical robot. Only a person standing at the
robot deploys. `.claude/settings.json` denies it as a backstop.

## Architecture

- `Main` → `Robot` (an AdvantageKit `LoggedRobot`) → `RobotContainer`, which builds subsystems,
  button bindings, PathPlanner named commands and the auto choosers. **`RobotContainer` keeps
  everything in `static` fields**, and other classes reach into it (e.g. `RobotContainer.driveBase`).
- `Robot` picks the logging mode: real robot → USB log + NetworkTables; simulation → NetworkTables
  (open AdvantageScope); `Constants.ROBOT_TYPE == REPLAY` → replay a log file.
- **IO layer (AdvantageKit pattern).** Each hardware-facing part has an IO abstraction with an
  `@AutoLog` inputs class and one implementation per environment, chosen by `RobotBase.isReal()` and
  `Constants.ROBOT_TYPE`:
  - Swerve: `SwerveModuleIO` → `SwerveModuleIODevBot` (TalonFX drive, SPARK MAX steer, CANcoder),
    `SwerveModuleIOSIM`, `SwerveModuleIOSIM.SwerveModuleIOReplay`.
  - Gyro: `frc.util.FastGyros.GyroIO` → `PigeonIO`, `SimGyroIO`.
  - Vision: `VisionIO` → `VisionIOPhoton`, plus an empty replay IO inside `Vision`. No vision sim yet.
  - `XxxInputsAutoLogged` classes are **generated at compile time** by the AdvantageKit annotation
    processor. They are not in `src/`; don't look for them or create them.
- **`frc.util.MarinersController`** is the team's motor abstraction over TalonFX
  (`MarinersTalonFX`), SPARK MAX/FLEX (`MarinersSparkBase`) and a `DCMotorSim` (`MarinersSimMotor`).
  It does PID, feedforward, motion profiles, soft limits and position wrapping, either on the motor
  controller (`ControllerLocation.MOTOR`) or on the RIO (`RIO`). Each controller runs its own loop in
  a WPILib `Notifier` at 50 Hz, registered by `ControllerMaster`.
- Drive: `DriveBase` (pose estimator, PathPlanner `AutoBuilder` config, path-following overrides),
  `DriveBaseConstants` (geometry, PathPlanner PID/constraints), `DevBotConstants` (per-module CAN ids,
  offsets, gains; enum order = module order). Teleop: `DriveCommand` (default), `AimDriving`
  (drive while holding a heading), `MinorAdjust` (D-pad nudges).
- `frc.util.Elastic` is the vendored Elastic dashboard helper; `ElasticLayout.json` is in `src/main/deploy`.

## Conventions

- WPILib field coordinates: +X forward / away from the blue wall, +Y left, counter-clockwise positive.
  Distances in meters, angles in radians unless a name says otherwise; swerve steer references are
  rotations (`Rotation2d.getRotations()`).
- Module order everywhere is **front left, front right, back left, back right**
  (`SwerveModule.ModuleName`, `DevBotConstants`, `DriveBaseConstants.MODULE_TRANSLATIONS`).
  `DriveBaseConstantsTest` enforces this.
- Alliance: `Robot.isRedAlliance` is refreshed at startup and in `autonomousInit`; field-relative
  driving adds 180° on red. Use PathPlanner's `FlippingUtil` for poses.
- Constants live next to their subsystem (`XxxConstants`), not in `Constants.java`.
- Match the surrounding file's style (4-space indent in most files, 2 in a few). Spotless only
  removes unused imports and trims whitespace; it doesn't reformat.
- Log with `Logger.recordOutput("Subsystem/Name", value)`. Driver-facing values go to
  `SmartDashboard` (shown in Elastic).

## Testing

Tests are JUnit 5 in `src/test/java`, run by `./gradlew test`.

- Pure logic: plain JUnit (see `PIDFGainsTest`, `DriveBaseConstantsTest`).
- Robot behaviour: `RobotSimTest` boots the whole `RobotContainer` under the HAL simulator. Follow
  its pattern: `HAL.initialize(500, 0)`, `SimHooks.pauseTiming()`, then step the loop by hand
  (`SimHooks.stepTiming(0.02)` + `CommandScheduler.getInstance().run()`) so the motor notifiers run
  deterministically. Enable through `DriverStationSim` before scheduling commands, or the scheduler
  cancels them.
- Because `RobotContainer` is static, construct it **once per test class** (`@BeforeAll`) and put
  new robot-level tests in `RobotSimTest` rather than a new class that builds it again.
- Motors keep their last setpoint when a command ends. Test commands should command zero in their
  end action (`Commands.runEnd`), as `RobotSimTest.driveFor` does.

What tests and simulation can't check: real CAN wiring, encoder offsets, motor directions, camera
mounting and driver feel. Changes to `DevBotConstants`, inversions, current limits or vision
transforms need a person to try them on the robot; say so when proposing one.

## Known traps

- `src/main/deploy/pathplanner/` was deleted, so at startup `RobotConfig.fromGUISettings()` and the
  trench paths print `FileNotFoundException` and fall back to code constants, and the auto chooser
  only has "Do Nothing". This is expected until PathPlanner files are restored.
- `src/deploy/**` (note: not `src/main/deploy`) is never deployed; it is leftover clutter.
- 2026-game (REBUILT) code is still present: `HubTracker`, alliance-zone/hub helpers in
  `RobotContainer`, `Constants.FieldConstants`, `TrenchLocations`, trench paths. Ask before deleting
  it; see the roadmap.
- `DriveCommand` keeps max speeds in `static` fields changed by `slowSpeed()`/`fullSpeed()`.
- **Gain units.** For on-motor control (`ControllerLocation.MOTOR`), `MarinersTalonFX` and
  `MarinersSparkBase.setPIDFMotor` divide kP/kI/kD by the measurement gear ratio *and by 12* before
  sending them. Gains in the code (e.g. drive kP = 50) are therefore not Phoenix/REV units, and the
  tuned values depend on this scaling. Don't change either side alone.
- `MarinersSimMotor` only accepts voltage/duty-cycle output; position/velocity control must run on
  the RIO (`ControllerLocation.RIO`) in simulation.

## Git

- Work on the `Claudified` branch. Don't push or open PRs unless asked.
- One logical change per commit; run `./gradlew test --offline` before committing.
- `gradlew` must keep its executable bit (`git update-index --chmod=+x gradlew`) or CI and macOS fail.
