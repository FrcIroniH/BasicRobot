# BasicRobot

FRC team 8223 robot code: a **season-agnostic** swerve drivetrain + PhotonVision base that each
season's robot builds on. WPILib 2026 (Java 17), command-based, AdvantageKit logging.
Vendor libs: Phoenix 6 (TalonFX, CANcoder, Pigeon2), REVLib (SPARK MAX), PathPlannerLib, photonlib.
Each swerve module: one Kraken X60 drive (TalonFX), a NEO steer on a SPARK MAX (may become a Kraken;
see the known issues), a CANcoder. Gyro: Pigeon 2.

- Roadmap and team decisions: [docs/ROADMAP.md](docs/ROADMAP.md).
- Known issues, deferred on purpose: [docs/KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md). When you find a
  problem outside the task at hand, add it there instead of fixing it in passing. When you fix one,
  delete its entry in the same commit.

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

- `Main` → `Robot` (an AdvantageKit `LoggedRobot`) → one `RobotContainer` instance, which builds
  subsystems, button bindings, PathPlanner named commands and the auto choosers. Its fields are
  package-private so `RobotSimTest` can reach them. Remaining statics: `Robot.isRedAlliance`,
  `Robot`'s `Field2d` (`setRobotPoseOnField`) and `DriveCommand`'s speed limits.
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
  offsets, gains; enum order = module order). Teleop: `DriveCommand` (default), `MinorAdjust`
  (D-pad nudges), L1 slow mode, PS button resets the heading.
- Autos: PathPlanner files in `src/main/deploy/pathplanner/` (`settings.json`, one path and one auto,
  both "Do Nothing"). `RobotContainer.DEFAULT_AUTO` names the default auto. Named commands go in
  `configureNamedCommands()`, which must run before `configureChoosers()` builds the autos.
- `frc.util.Elastic` is the vendored Elastic dashboard helper; `ElasticLayout.json` is in `src/main/deploy`.

## Conventions

- WPILib field coordinates: +X forward / away from the blue wall, +Y left, counter-clockwise positive.
  Distances in meters, angles in radians unless a name says otherwise; swerve steer references are
  rotations (`Rotation2d.getRotations()`).
- Module order everywhere is **front left, front right, back left, back right**
  (`SwerveModule.ModuleName`, `DevBotConstants`, `DriveBaseConstants.MODULE_TRANSLATIONS`).
  `DriveBaseConstantsTest` enforces this.
- Alliance: `Robot.isRedAlliance` is refreshed at the start of every `robotPeriodic`
  (`Robot.updateAlliance()`); field-relative driving adds 180° on red. Use PathPlanner's
  `FlippingUtil` for poses.
- No game-specific code in BasicRobot (field elements, game pieces, game autos). That belongs in the
  season's robot.
- Constants live next to their subsystem (`XxxConstants`), not in `Constants.java`.
- Match the surrounding file's style (4-space indent in most files, 2 in a few). Spotless only
  removes unused imports and trims whitespace; it doesn't reformat.
- Log with `Logger.recordOutput("Subsystem/Name", value)`. Driver-facing values go to
  `SmartDashboard` (shown in Elastic).

## Testing

Tests are JUnit 5 in `src/test/java`, run by `./gradlew test`.

- Pure logic: plain JUnit (see `PIDFGainsTest`, `DriveBaseConstantsTest`).
- PathPlanner files: `PathPlannerFilesTest` checks `settings.json` against
  `DriveBaseConstants.PathPlanner.ROBOT_CONFIG` and that the "Do Nothing" path and auto load.
- Robot behaviour: `RobotSimTest` boots the whole `RobotContainer` under the HAL simulator. Follow
  its pattern: `HAL.initialize(500, 0)`, `SimHooks.pauseTiming()`, then step the loop by hand with
  its `step()`, which mirrors `Robot.robotPeriodic` (`SimHooks.stepTiming(0.02)`,
  `Robot.updateAlliance()`, `CommandScheduler.getInstance().run()`, `robot.periodic()`) so the
  motor notifiers run deterministically. Enable through `DriverStationSim` before scheduling
  commands, or the scheduler cancels them. Press buttons and sticks with `PS5ControllerSim` and
  `DriverStationSim.notifyNewData()`.
- Construct `RobotContainer` **once per test class** (`@BeforeAll`) and put new robot-level tests in
  `RobotSimTest`. It's an instance, but `AutoBuilder`, the motor `Notifier`s, the scheduler and the
  HAL are process-wide: a second robot in the same JVM would add a second set of bindings and
  motor loops next to the first.
- `LoggedDashboardChooser.get()` only changes after its `periodic()`, which the AdvantageKit Logger
  calls on the robot. Tests call `robot.autoChooser.periodic()` themselves.
- Motors keep their last setpoint when a command ends. Test commands should command zero in their
  end action (`Commands.runEnd`), as `RobotSimTest.driveFor` does.

What tests and simulation can't check: real CAN wiring, encoder offsets, motor directions, camera
mounting and driver feel. Changes to `DevBotConstants`, inversions, current limits or vision
transforms need a person to try them on the robot; say so when proposing one.

## Known traps

- **Two robot configs.** PathPlanner reads `pathplanner/settings.json`; if that fails,
  `DriveBase` falls back to `DriveBaseConstants.PathPlanner.ROBOT_CONFIG` (built from
  `DevBotConstants`). Change mass, MOI, wheel, gearing, motor or module positions in both;
  `PathPlannerFilesTest` fails if they disagree.
- The "Do Nothing" auto doesn't follow the "Do Nothing" path on purpose: following a path drives to
  its start pose. Keep both files; PathPlanner's GUI and `DEFAULT_AUTO` expect them.
- `DriveCommand` keeps max speeds in `static` fields changed by `slowSpeed()`/`fullSpeed()`.
- **Gain units.** For on-motor control (`ControllerLocation.MOTOR`), `MarinersTalonFX` and
  `MarinersSparkBase.setPIDFMotor` divide kP/kI/kD by the measurement gear ratio *and by 12* before
  sending them. Gains in the code (e.g. drive kP = 50) are therefore not Phoenix/REV units, and the
  tuned values depend on this scaling. Don't change either side alone.
- `MarinersSimMotor` only accepts voltage/duty-cycle output; position/velocity control must run on
  the RIO (`ControllerLocation.RIO`) in simulation.

## Starting a new season

BasicRobot stays season-agnostic; the season's robot code builds on it. Things tied to the game year:

1. Update GradleRIO and `vendordeps/`. `VisionConstants.FIELD_LAYOUT` loads WPILib's
   `kDefaultField`, which is the new field's AprilTag layout once WPILib is updated.
2. Set `"field_game"` in `src/main/deploy/ElasticLayout.json` (still "Rebuilt") and `"field"` in
   `AdvantageScope Layout.json` (still "FRC:2026 Field").
3. Measure the robot (mass, MOI, bumper size) and update `settings.json` and `ROBOT_CONFIG` together.
4. Add mechanisms as subsystems with an IO layer and a sim IO, register PathPlanner named commands in
   `configureNamedCommands()`, and build the season's autos in PathPlanner.

## Git

- Work on the `Claudified` branch. Don't push or open PRs unless asked.
- One logical change per commit; run `./gradlew test --offline` before committing.
- `gradlew` must keep its executable bit (`git update-index --chmod=+x gradlew`) or CI and macOS fail.
