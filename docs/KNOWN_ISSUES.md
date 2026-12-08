# Known issues

Problems we know about and have chosen to fix later. Each entry says where the problem is, what goes
wrong, and a suggested fix. When you fix one, delete its entry in the same commit and add the test
that proves the fix. When you find a new problem that doesn't need fixing right away, add it here
instead of fixing it in passing.

Started 2026-12-08 on the `Claudified` branch.

## Needs a check on the robot

### Robot yaws when it starts strafing

*Where:* swerve steer control (`SwerveModule`, `DevBotConstants` steer gains).

In simulation, a strafe from rest yaws the robot about 5° over 2 s. The modules steer from 0° to 90°
at different rates because the steer gains differ per module, so for a moment the wheels push in
different directions. `RobotSimTest` allows 10° of heading change on the strafe test because of this.

*Status:* the team will check whether the real robot does the same. If it does, consider holding
the heading in `DriveCommand` while there's no rotation input, or matching the steer gains.

## Bugs

### `LocalADStarAK` is never registered

*Where:* `frc.util.LocalADStarAK`, `DriveBase` constructor.

The AdvantageKit-friendly pathfinder exists, but nothing calls
`Pathfinding.setPathfinder(new LocalADStarAK())`. PathPlanner's default pathfinder runs on a
background thread, so `DriveBase.findPath` / `pathFindToPathAndFollow` give different results in
log replay than on the robot.

*Fix:* call `Pathfinding.setPathfinder(new LocalADStarAK())` once, before `AutoBuilder.configure`
in `DriveBase`. Test that a pathfinding command produces a path in simulation.

### Simulated motor current is NaN when idle

*Where:* `MarinersSimMotor.updateInputs`.

`currentOutput = powerOutput / voltageOutput` is `0 / 0 = NaN` whenever the motor's output voltage
is 0, so the logged current for every simulated motor is NaN (or ±∞) when it is stopped.

*Fix:* use the sim's current directly (`motor.getCurrentDrawAmps()`), or return 0 when the output
voltage is 0. Test with a stopped `MarinersSimMotor`.

### SPARK iZone is scaled like a gain

*Where:* `MarinersSparkBase.setPIDFMotor`, `controller.iZone(gains.getIZone() / measurements.getGearRatio() / 12)`.

kP, kI and kD are divided by the gear ratio and by 12 to convert the team's units to REV units
(see "Gain units" in `CLAUDE.md`). iZone is an error threshold, not a gain, so it should be
converted to motor units (`* gearRatio`) and not divided by 12. Today the iZone sent to the SPARK
is far too small.

Nothing is affected yet: the only SPARKs are the steer motors, and they run their loop on the RIO
(`ControllerLocation.RIO`), so `setPIDFMotor` is never used. Fix it, with a unit test of the
conversion, before a SPARK closes a loop on the motor. `MarinersTalonFX` has no iZone, so check that the two stay consistent.

### Short `PIDFGains` constructors switch the integral off

*Where:* `PIDFGains` constructors without an `iZone` argument, and `PIDFGains.fromController`.

They set iZone to 0. `createPIDController()` passes that to WPILib's `PIDController.setIZone`, which
resets the integral whenever the error is larger than iZone, so with 0 the I term never builds up.
A RIO loop built from `new PIDFGains(kP, kI, kD)` with kI > 0 silently runs as PD.

Nothing is affected today: the steer gains pass an explicit iZone (0.05), and the PathPlanner gains
go through `createPIDConstants()`, which uses an infinite iZone. Live PID tuning on the motor
(`fromController`) also drops tolerance and iZone, which only matters once the SPARK iZone bug is fixed.

*Fix:* default iZone to `Double.POSITIVE_INFINITY` and have `fromController` copy the controller's
iZone and tolerance. Convert infinity to 0 ("off") before sending it to a SPARK. Add a
`PIDFGainsTest` case.

### `VisionIOPhoton.targetIDs` keeps only the last frame, and goes stale

*Where:* `VisionIOPhoton.updateInputs`.

`inputs.targetIDs` is overwritten for every pipeline result in the loop, so only the last frame's
tags are logged. When no results arrive it isn't cleared, so the previous loop's tags stay in the
log and in `Vision/<camera>/Target Locations`.

*Fix:* collect tag ids across all results and reset the array at the start of `updateInputs`.
Low priority: it only affects logging.

### Vision hard-resets odometry and gyro every 2.5 s

*Where:* `Vision.periodic` (`frame.tagCount() > 2 && ... > 2.5`), `resetOdometryCallback`.

Whenever a frame that passed the rejection filters sees 3 or more tags, and at most every 2.5 s,
vision calls `DriveBase.reset(pose)`. This replaces the fused pose and also resets the gyro heading
to the vision heading. One bad multi-tag frame can therefore jump the robot's heading, and
field-relative driving with it, mid-match.

*Fix:* decide whether the hard reset is wanted at all (pose-estimator fusion with tight std-devs
usually does the job). If it stays, don't reset the gyro from it, and gate it on low ambiguity and
low speed. Needs a robot check either way.

### `DriveBase.reset` logs inputs a second time

*Where:* `DriveBase.reset`.

It calls `modules[i].modulePeriodic()` and `Logger.processInputs(getName(), inputs)` outside
`periodic`. Inputs should be read once per loop; extra reads inside a command make replay differ
from the real run.

*Fix:* read the latest module positions that `periodic` already logged instead of polling again.

### `setIdleMode` in simulation spams warnings

*Where:* `SwerveModuleIOSIM.setIdleMode`.

Every call prints `dummy this is a simulation` to the Driver Station console. Make it a no-op.

## Missing features

### No vision simulation

*Where:* `Vision` (only `VisionIOPhoton` and an empty replay IO).

Pose fusion and the rejection filters (location, ambiguity, distance, std-devs) never run in
simulation or tests.

*Fix:* add a `VisionIOSim` using PhotonVision's `VisionSystemSim` with the camera transforms from
`VisionConstants`. Pull the filters in `Vision.periodic` out into pure functions and unit-test them.

### Build metadata in logs

*Where:* `Robot` constructor, `build.gradle`.

`Logger.recordMetadata("ProjectName", "MyProject")` is a placeholder, and logs don't record which
commit produced them.

*Fix:* set the real project name, and add the `gversion` Gradle plugin to generate a `BuildConstants`
class with git SHA, branch, dirty flag and build date, then record each as metadata.

## Cleanup

- **`magentHleath`**: typo in `SwerveModuleIO` inputs (logged key); should be `magnetHealth`.
  Renaming changes the log key, so AdvantageScope layouts that use it need updating too.
- **`DriveCommand` speed limits are `static`**: `slowSpeed()`/`fullSpeed()` change static
  `MAX_*` fields, so the slow mode leaks between command instances. Make them instance state.
- **`Robot` statics used by subsystems**: `Robot.isRedAlliance` and `Robot.setRobotPoseOnField`
  (static `Field2d`) are read from `DriveCommand`, `MinorAdjust` and `DriveBase`. Passing them in
  would remove the last hidden coupling to `Robot`.
- **PathPlanner robot size is a placeholder**: `robotWidth`/`robotLength` in
  `src/main/deploy/pathplanner/settings.json` are 0.9 m. Measure with bumpers. They only affect the
  PathPlanner GUI, not robot code. Mass (63 kg) and MOI (6.0) should also be measured.
- **VisualVM hostname**: `build.gradle` sets `-Djava.rmi.server.hostname=10.TE.AM.2`, the WPILib
  template placeholder. For team 8223 it should be `10.82.23.2`.
- **AdvantageScope layout uses a camera that doesn't exist**: `AdvantageScope Layout.json` reads
  `Vision/Back Camera/...`; the cameras are `Front Camera` and `Right Camera`.
- **Dashboard field images are season-specific**: `"field_game": "Rebuilt"` in
  `src/main/deploy/ElasticLayout.json` and `"field": "FRC:2026 Field"` in
  `AdvantageScope Layout.json`. Update them each season (see the new-season checklist in
  `CLAUDE.md`).

## Planned: steer motor swap

The team may replace the SPARK MAX steer motor with a Kraken. WPILib 2026's `DCMotor` has
`getKrakenX60` and `getKrakenX44` but no X40 model, so confirm the exact motor first. What changes:

- `SwerveModuleIODevBot`: the steer becomes a `MarinersTalonFX` instead of a `MarinersSparkBase`.
- `SwerveModuleIOSIM`: steer model `DCMotor.getNEO(1)` → the new motor.
- `DevBotConstants`: steer CAN ids, steer gains and KS/KV/KA (re-tune on the robot; remember the
  on-motor gain scaling in `CLAUDE.md`), current limits, inversions.
- The SPARK iZone bug above stops mattering for the drivetrain, but stays in `MarinersSparkBase`.

Everything here needs a person to verify on the robot.
