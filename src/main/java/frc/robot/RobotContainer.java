// Copyright (c) FIRST and other WPILib contributors.

// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.BooleanSupplier;

import org.json.simple.parser.ParseException;
import org.littletonrobotics.conduit.ConduitApi;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.button.*;
import frc.robot.commands.Drive.DriveCommand;
import frc.robot.commands.Drive.MinorAdjust;
import frc.robot.commands.Drive.MinorAdjust.AdjustmentDirection;
import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.robot.subsystems.Vision.Vision;


/**
 * Builds the subsystems, button bindings and auto choosers. Owned by {@link Robot}, which calls
 * {@link #periodic()} every loop and {@link #getAuto()} when autonomous starts.
 */
public class RobotContainer {
    /** Name of the default auto: the PathPlanner auto in deploy/pathplanner/autos that does nothing. */
    public static final String DEFAULT_AUTO = "Do Nothing";

    private final Alert controllerDisconnected = new Alert("Drive Controller Disconnect", AlertType.kError);
    private final Alert brownoutBattery = new Alert("BROWNOUT", AlertType.kError);

    private final CommandPS5Controller driveController = new CommandPS5Controller(0);

    // Package-private so tests in frc.robot can reach them.
    final DriveBase driveBase;
    final Vision vision;

    final LoggedDashboardChooser<Command> autoChooser = new LoggedDashboardChooser<>("chooser");
    final LoggedDashboardChooser<String> sideChooser = new LoggedDashboardChooser<>("sideChooser");
    private final Map<String, Command> mirroredAutoMap = new HashMap<>();

    public RobotContainer() {
        driveBase = new DriveBase();
        vision = new Vision(driveBase::addVisionMeasurement, driveBase::getPose, driveBase::reset);

        configureNamedCommands();
        configureDriveBindings();
        configureChoosers();
    }

    //#region Commands
    private void configureDriveBindings(){
        new Trigger(RobotState::isTeleop).and(RobotState::isEnabled).whileTrue(
            new StartEndCommand(() ->driveBase.setDefaultCommand(new DriveCommand(driveBase, driveController)),
            driveBase::removeDefaultCommand)
            .ignoringDisable(true));

        driveController.PS().onTrue(driveBase.resetOnlyDirection());

        driveController.povRight().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.RIGHT));
        driveController.povLeft().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.LEFT));
        driveController.povUp().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.FORWARD));
        driveController.povDown().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.BACKWARDS));
        driveController.povUpLeft().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.FRONT_LEFT));
        driveController.povUpRight().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.FRONT_RIGHT));
        driveController.povDownLeft().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.BACK_LEFT));
        driveController.povDownRight().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.BACK_RIGHT));

        driveController.L1().whileTrue(Commands.startEnd(DriveCommand::slowSpeed, DriveCommand::fullSpeed).withName("Slow Mode"));
    }

    /**
     * Register PathPlanner named commands here (NamedCommands.registerCommand).
     * Must run before configureChoosers(): autos are built there and look their named commands up on creation.
     */
    private void configureNamedCommands(){
    }
    //#endregion

    //#region Choosers
    private void configureChoosers(){
        List<String> namesOfAutos = AutoBuilder.getAllAutoNames();
        List<PathPlannerAuto> listOfAutos = new ArrayList<>();

        for (String autoName : namesOfAutos) {
            listOfAutos.add(new PathPlannerAuto(autoName));
            //the mirrored version runs when the "left" side is chosen
            mirroredAutoMap.put(autoName, new PathPlannerAuto(autoName, true));
        }

        listOfAutos.forEach(auto -> autoChooser.addOption(auto.getName(), auto));

        // The default is PathPlanner's "Do Nothing" auto; an empty command stands in if its file is missing.
        Command defaultAuto = listOfAutos.stream()
            .filter(auto -> auto.getName().equals(DEFAULT_AUTO))
            .<Command>map(auto -> auto)
            .findFirst()
            .orElseGet(() -> Commands.none().withName(DEFAULT_AUTO));
        autoChooser.addDefaultOption(DEFAULT_AUTO, defaultAuto);
        SmartDashboard.putData("chooser", autoChooser.getSendableChooser());

        new Trigger(RobotState::isEnabled).and(RobotState::isTeleop).onTrue(new InstantCommand(() -> Robot.clearObjectPoseField("AutoPath")).ignoringDisable(true));
        new Trigger(RobotState::isDisabled).and(autoChoiceChanged()).onTrue(new InstantCommand(() -> updateFieldFromAuto(autoChooser.get().getName())).ignoringDisable(true));

        //configure the chooser for the side relative to the driver station.
        //the default is right because the routes are planned for right.
        sideChooser.addDefaultOption("right", "right");
        sideChooser.addOption("left", "left");

        SmartDashboard.putData("sideChooser",sideChooser.getSendableChooser());
    }

    private static void updateFieldFromAuto(String autoName) {
        List<Pose2d> poses = new ArrayList<>();

        try {
            PathPlannerAuto.getPathGroupFromAutoFile(autoName).forEach(path -> {
                poses.addAll(path.getPathPoses());
            });
        } catch (IOException | ParseException e) {
            DriverStation.reportError("Error loading auto path", e.getStackTrace());
        }

        Robot.setTrajectoryField("AutoPath", poses);
    }

    /** True once each time the selected auto changes, so the field preview is redrawn. */
    private BooleanSupplier autoChoiceChanged() {
        return new BooleanSupplier() {
            private String lastAutoName = null;

            @Override
            public boolean getAsBoolean() {
                if (autoChooser.get() == null) return false;

                String currentAutoName = autoChooser.get().getName();

                try {
                    return !Objects.equals(lastAutoName, currentAutoName);
                } finally {
                    lastAutoName = currentAutoName;
                }
            }
        };
    }

    /** The selected auto, mirrored when the left side is chosen (options without a mirrored version run as-is). */
    public Command getAuto(){
        Command selected = autoChooser.get();
        if (selected == null || "right".equals(sideChooser.get())) return selected;
        return mirroredAutoMap.getOrDefault(selected.getName(), selected);
    }
    //#endregion

    //#region Periodic Updates
    /** Called by Robot.robotPeriodic after the command scheduler runs. */
    public void periodic(){
        pollAlerts();
        updateElastic();
    }

    private void pollAlerts(){
        controllerDisconnected.set(!driveController.isConnected());
        brownoutBattery.set(RobotController.isBrownedOut());
    }

    private void updateElastic(){
        SmartDashboard.putNumber("Battery Voltage", RobotController.getBatteryVoltage());
        SmartDashboard.putNumber("Robot Velocity", driveBase.getVelocity());
        SmartDashboard.putNumber("Match Time", Timer.getMatchTime());
        SmartDashboard.putNumber("PDH Voltage", ConduitApi.getInstance().getPDPVoltage());
    }
    //#endregion
}
