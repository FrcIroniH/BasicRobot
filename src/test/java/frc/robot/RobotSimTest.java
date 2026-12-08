package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.PS5ControllerSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.util.MarinersController.ControllerMaster;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Boots the whole robot in simulation (no hardware) and drives it.
 *
 * Time is paused and stepped by hand, so the MarinersController notifiers and the
 * command scheduler run deterministically: one {@link #step} is one 20 ms robot loop.
 *
 * One robot is built for the whole class: PathPlanner's AutoBuilder, the motor notifiers, the
 * command scheduler and the HAL are process-wide, so a second RobotContainer would share them.
 */
class RobotSimTest {
    private static final double LOOP_SECONDS = 0.02;

    private static RobotContainer robot;
    private static PS5ControllerSim driver;

    @BeforeAll
    static void bootRobot() {
        assertTrue(HAL.initialize(500, 0), "HAL failed to initialize");
        SimHooks.pauseTiming();

        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();

        robot = new RobotContainer();
        driver = new PS5ControllerSim(0);
    }

    @AfterAll
    static void shutDown() {
        ControllerMaster.getInstance().stopLoop();
        CommandScheduler.getInstance().cancelAll();
        SimHooks.resumeTiming();
    }

    /**
     * Brings the drivetrain to a stop with the modules straight, then zeroes the pose.
     * Motors keep their last setpoint when a command ends, so without this one test's
     * motion would leak into the next.
     */
    @BeforeEach
    void resetRobot() {
        CommandScheduler.getInstance().cancelAll();
        driver.setLeftX(0);
        driver.setLeftY(0);
        driver.setRightX(0);
        driver.notifyNewData();
        setAlliance(AllianceStationID.Blue1);
        driveFor(new ChassisSpeeds(), 25);
        robot.driveBase.reset(new Pose2d());
        step(1);
    }

    /** Drives with robot-relative speeds for some loops, then commands zero speed. */
    private static void driveFor(ChassisSpeeds speeds, int loops) {
        DriveBase driveBase = robot.driveBase;
        Command command = Commands.runEnd(
                () -> driveBase.drive(speeds),
                () -> driveBase.drive(new ChassisSpeeds()),
                driveBase);

        setEnabled(true);
        CommandScheduler.getInstance().schedule(command);
        step(loops);
        command.cancel();
        setEnabled(false);
    }

    /** Runs the robot loop the same way Robot.robotPeriodic does. */
    private static void step(int loops) {
        for (int i = 0; i < loops; i++) {
            SimHooks.stepTiming(LOOP_SECONDS);
            DriverStationSim.notifyNewData();
            Robot.updateAlliance();
            CommandScheduler.getInstance().run();
            robot.periodic();
        }
    }

    private static void setEnabled(boolean enabled) {
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    private static void setAlliance(AllianceStationID station) {
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
    }

    /** Pushes the left stick forward in teleop for one second; returns where the robot ended up. */
    private static Pose2d driveTeleopStickForward() {
        driver.setLeftY(-0.3); // PS5 sticks read negative when pushed forward
        driver.notifyNewData();
        setEnabled(true); // not autonomous, so teleop: DriveCommand becomes the default command
        step(50);
        driver.setLeftY(0);
        driver.notifyNewData();
        step(10);
        setEnabled(false);
        return robot.driveBase.getPose();
    }

    @Test
    void teleopForwardOnBlueDrivesAwayFromBlueWall() {
        Pose2d pose = driveTeleopStickForward();
        assertTrue(pose.getX() > 0.5, "blue forward should be +X, pose was " + pose);
        assertEquals(0.0, pose.getY(), 0.15, "robot drifted sideways: " + pose);
    }

    /**
     * The alliance has to be picked up while running, not only at boot or in autonomousInit:
     * after a mid-match code restart, teleop starts without autonomousInit.
     */
    @Test
    void teleopForwardOnRedDrivesAwayFromRedWall() {
        setAlliance(AllianceStationID.Red1);
        Pose2d pose = driveTeleopStickForward();
        assertTrue(Robot.isRedAlliance, "alliance was not refreshed while running");
        assertTrue(pose.getX() < -0.5, "red forward should be -X, pose was " + pose);
        assertEquals(0.0, pose.getY(), 0.15, "robot drifted sideways: " + pose);
    }

    @Test
    void robotBootsAndRunsWhileDisabled() {
        assertNotNull(robot.driveBase);
        assertNotNull(robot.vision);
        step(50);
    }

    @Test
    void defaultAutoIsPathPlannerDoNothingAndStaysStill() {
        // The logger normally refreshes the choosers each loop; it isn't running in tests.
        robot.autoChooser.periodic();
        robot.sideChooser.periodic();

        Command auto = robot.getAuto();
        assertNotNull(auto, "no auto selected");
        assertEquals(RobotContainer.DEFAULT_AUTO, auto.getName());
        assertTrue(auto instanceof PathPlannerAuto, "default auto should come from deploy/pathplanner, got " + auto);

        Pose2d before = robot.driveBase.getPose();
        DriverStationSim.setAutonomous(true);
        setEnabled(true);
        CommandScheduler.getInstance().schedule(auto);
        step(50);
        setEnabled(false);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.notifyNewData();

        Pose2d after = robot.driveBase.getPose();
        assertEquals(0.0, after.getTranslation().getDistance(before.getTranslation()), 0.01, "robot moved: " + after);
        assertEquals(before.getRotation().getDegrees(), after.getRotation().getDegrees(), 1.0, "robot turned: " + after);
    }

    @Test
    void drivingForwardMovesRobotForward() {
        driveFor(new ChassisSpeeds(1.0, 0, 0), 100); // 2 seconds at 1 m/s

        Pose2d pose = robot.driveBase.getPose();
        assertTrue(pose.getX() > 1.0, "expected robot to move ~2 m forward, pose was " + pose);
        assertEquals(0.0, pose.getY(), 0.15, "robot drifted sideways: " + pose);
        assertEquals(0.0, pose.getRotation().getDegrees(), 5.0, "robot turned: " + pose);
    }

    @Test
    void drivingLeftMovesRobotLeft() {
        driveFor(new ChassisSpeeds(0, 1.0, 0), 100);

        Pose2d pose = robot.driveBase.getPose();
        assertTrue(pose.getY() > 1.0, "expected robot to move ~2 m left (+Y), pose was " + pose);
        assertEquals(0.0, pose.getX(), 0.2, "robot drifted forward/back: " + pose);
        // Starting from rest the modules steer 0 -> 90 deg at slightly different rates (per-module sim
        // gains differ), which yaws the robot ~5 deg in sim. The tolerance only guards against gross errors.
        assertEquals(0.0, pose.getRotation().getDegrees(), 10.0, "robot turned: " + pose);
    }

    @Test
    void rotatingCounterClockwiseIncreasesHeading() {
        driveFor(new ChassisSpeeds(0, 0, 1.0), 50); // 1 second at 1 rad/s

        Pose2d pose = robot.driveBase.getPose();
        assertTrue(pose.getRotation().getRadians() > 0.5, "expected CCW (positive) rotation, pose was " + pose);
        assertEquals(0.0, pose.getTranslation().getNorm(), 0.15, "robot translated while spinning: " + pose);
    }
}
