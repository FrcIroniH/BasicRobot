package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.DriveTrain.DriveBaseConstants;
import org.junit.jupiter.api.Test;

/** Checks the PathPlanner project in src/main/deploy/pathplanner loads and agrees with the code. */
class PathPlannerFilesTest {
    private static final double EPS = 1e-6;

    /**
     * DriveBase prefers settings.json over DriveBaseConstants.PathPlanner.ROBOT_CONFIG, and
     * PathPlannerLib warns when the two differ, so they must describe the same robot.
     */
    @Test
    void settingsJsonMatchesCodeConfig() throws Exception {
        RobotConfig gui = RobotConfig.fromGUISettings();
        RobotConfig code = DriveBaseConstants.PathPlanner.ROBOT_CONFIG;

        assertTrue(gui.isHolonomic);
        assertEquals(code.massKG, gui.massKG, EPS, "robotMass");
        assertEquals(code.MOI, gui.MOI, EPS, "robotMOI");

        assertEquals(code.moduleLocations.length, gui.moduleLocations.length);
        for (int i = 0; i < code.moduleLocations.length; i++) {
            assertEquals(code.moduleLocations[i].getX(), gui.moduleLocations[i].getX(), EPS, "module " + i + " x");
            assertEquals(code.moduleLocations[i].getY(), gui.moduleLocations[i].getY(), EPS, "module " + i + " y");
        }

        ModuleConfig c = code.moduleConfig;
        ModuleConfig g = gui.moduleConfig;
        assertEquals(c.wheelRadiusMeters, g.wheelRadiusMeters, EPS, "driveWheelRadius");
        assertEquals(c.maxDriveVelocityMPS, g.maxDriveVelocityMPS, EPS, "maxDriveSpeed");
        assertEquals(c.wheelCOF, g.wheelCOF, EPS, "wheelCOF");
        assertEquals(c.driveCurrentLimit, g.driveCurrentLimit, EPS, "driveCurrentLimit");
        // Same motor type, count and gearing give the same motor model.
        assertEquals(c.driveMotor.KtNMPerAmp, g.driveMotor.KtNMPerAmp, EPS, "drive motor torque constant");
        assertEquals(c.driveMotor.freeSpeedRadPerSec, g.driveMotor.freeSpeedRadPerSec, EPS, "drive motor free speed");
        assertEquals(c.driveMotor.stallTorqueNewtonMeters, g.driveMotor.stallTorqueNewtonMeters, EPS, "drive motor stall torque");
    }

    @Test
    void doNothingPathStaysInPlace() throws Exception {
        PathPlannerPath path = PathPlannerPath.fromPathFile("Do Nothing");

        Pose2d start = path.getPathPoses().get(0);
        for (Pose2d pose : path.getPathPoses()) {
            assertEquals(0.0, pose.getTranslation().getDistance(start.getTranslation()), EPS, "path moves");
        }

        PathPlannerTrajectory trajectory = path.generateTrajectory(
                new ChassisSpeeds(), Rotation2d.kZero, DriveBaseConstants.PathPlanner.ROBOT_CONFIG);
        assertTrue(Double.isFinite(trajectory.getTotalTimeSeconds()), "trajectory time is not finite");
    }

    @Test
    void doNothingAutoFollowsNoPaths() throws Exception {
        assertTrue(PathPlannerAuto.getPathGroupFromAutoFile("Do Nothing").isEmpty());
    }
}
