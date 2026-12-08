package frc.robot.subsystems.DriveTrain;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.HashSet;
import java.util.Set;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.subsystems.DriveTrain.SwerveModules.DevBotConstants;
import frc.robot.subsystems.DriveTrain.SwerveModules.SwerveModule;
import org.junit.jupiter.api.Test;

/**
 * DriveBase, SwerveModuleIODevBot and SwerveModuleIOSIM all index modules by position
 * (modules[i], DevBotConstants.values()[name.ordinal()], MODULE_TRANSLATIONS[i]).
 * These tests make sure the three orderings never drift apart.
 */
class DriveBaseConstantsTest {

    @Test
    void moduleConstantsMatchModuleNameOrder() {
        SwerveModule.ModuleName[] names = SwerveModule.ModuleName.values();
        DevBotConstants[] constants = DevBotConstants.values();

        assertEquals(4, names.length);
        assertEquals(names.length, constants.length);
        for (int i = 0; i < names.length; i++) {
            assertEquals(names[i].name().toUpperCase(), constants[i].name(),
                    "DevBotConstants must be declared in the same order as SwerveModule.ModuleName");
        }
    }

    @Test
    void moduleTranslationsMatchModuleNames() {
        Translation2d[] t = DriveBaseConstants.MODULE_TRANSLATIONS;
        assertEquals(4, t.length);

        // WPILib convention: +X is robot forward, +Y is robot left.
        assertTrue(t[0].getX() > 0 && t[0].getY() > 0, "index 0 must be front left");
        assertTrue(t[1].getX() > 0 && t[1].getY() < 0, "index 1 must be front right");
        assertTrue(t[2].getX() < 0 && t[2].getY() > 0, "index 2 must be back left");
        assertTrue(t[3].getX() < 0 && t[3].getY() < 0, "index 3 must be back right");
    }

    // CAN ids only need to be unique per device type (a TalonFX and a CANcoder may share an id).
    @Test
    void canIdsAreUniquePerDeviceType() {
        Set<Integer> driveIds = new HashSet<>();
        Set<Integer> steerIds = new HashSet<>();
        Set<Integer> encoderIds = new HashSet<>();
        for (DevBotConstants module : DevBotConstants.values()) {
            assertTrue(driveIds.add(module.DRIVE_MOTOR_ID), "duplicate drive motor id " + module.DRIVE_MOTOR_ID);
            assertTrue(steerIds.add(module.STEER_MOTOR_ID), "duplicate steer motor id " + module.STEER_MOTOR_ID);
            assertTrue(encoderIds.add(module.ABSOLUTE_ENCODER_ID), "duplicate CANcoder id " + module.ABSOLUTE_ENCODER_ID);
        }
    }

    @Test
    void physicalConstantsAreSane() {
        assertTrue(DevBotConstants.MAX_WHEEL_LINEAR_VELOCITY > 0);
        assertTrue(DevBotConstants.WHEEL_RADIUS_METERS > 0);
        assertEquals(2 * Math.PI * DevBotConstants.WHEEL_RADIUS_METERS,
                DevBotConstants.WHEEL_CIRCUMFERENCE_METERS, 1e-9);
    }
}
