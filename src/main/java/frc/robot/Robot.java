// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.List;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.util.Elastic;


public class Robot extends LoggedRobot {
    private final RobotContainer robotContainer;
    private Command autonomousCommand;
    public static boolean isRedAlliance = false;

    private static final Field2d field = new Field2d();


    public Robot() {
        Logger.recordMetadata("ProjectName", "MyProject");

        if (isReal()) {
            Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
            Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
        }
        else if (Constants.ROBOT_TYPE == Constants.RobotType.REPLAY) {
            setUseTiming(false); // Run as fast as possible
            String logPath = LogFileUtil.findReplayLog(); // Pull the replay log from AdvantageScope (or prompt the user)
            Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
            Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim"))); // Save outputs to a new log
        }
        else {
            // Physics simulation: the IO layers pick their SIM implementations, view live in AdvantageScope
            Logger.addDataReceiver(new NT4Publisher());
        }

        SignalLogger.enableAutoLogging(false);
        DataLogManager.stop();

        updateAlliance();

        Logger.start();

        robotContainer = new RobotContainer();
        PathPlannerLogging.setLogTargetPoseCallback(pose -> Logger.recordOutput("Pathplanner/Current Path Target", pose));
        PathPlannerLogging.setLogActivePathCallback(path -> Logger.recordOutput("Pathplanner/Current Path", path.toArray(new Pose2d[0])));

        SmartDashboard.putData("Field", field);
        SmartDashboard.putData("Command Scheduler", CommandScheduler.getInstance());

        Elastic.selectTab(1);
    }

    /**
     * Refreshes {@link #isRedAlliance} from the Driver Station, keeping the last known value while it
     * reports none. Runs every loop: at boot the alliance is usually not known yet, and after a
     * mid-match code restart teleop starts without autonomousInit ever running.
     */
    static void updateAlliance() {
        DriverStation.getAlliance().ifPresent(alliance -> isRedAlliance = alliance == DriverStation.Alliance.Red);
    }

    public static void clearObjectPoseField(String name) {
        field.getObject(name).setPoses();
    }

    public static void setTrajectoryField(String name, List<Pose2d> poses) {
        field.getObject(name).setPoses(poses);
    }

    public static void setRobotPoseOnField(Pose2d pose) {
        field.setRobotPose(pose);
    }

    @Override
    public void robotInit(){
        WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
    }

    @Override
    public void robotPeriodic() {
        updateAlliance();
        CommandScheduler.getInstance().run();
        robotContainer.periodic();
    }

    @Override
    public void autonomousInit() {
        Elastic.selectTab(1);
        updateAlliance();

        autonomousCommand = robotContainer.getAuto();
        if (autonomousCommand != null){
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void autonomousExit(){
        Elastic.selectTab(0);
    }

    @Override
    public void teleopInit() {
        Robot.clearObjectPoseField("AutoPath");
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

}
