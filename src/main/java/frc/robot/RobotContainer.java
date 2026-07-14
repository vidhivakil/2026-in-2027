// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.Degrees;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.math.util.MathUtil;
import org.wpilib.smartdashboard.SendableChooser;
import org.wpilib.units.measure.Angle;

import frc.robot.constants.RobotConstants.DriveControlConstants;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.drive.gyro.Gyro;

public class RobotContainer {
    private SubsystemFactory subsystemFactory = new SubsystemFactory();
    public Gyro gyro = subsystemFactory.buildGyro();

    public DriveSubsystem drive = subsystemFactory.buildDriveSubsystem(gyro);

    // this is public because we need to run the visionPoseEstimator periodic from
    // Robot
   
    public CommandFactory commandFactory =
            new CommandFactory(
                    drive,
                    gyro);

    private static SendableChooser<Command> autoChooser = new SendableChooser<>();
    private static SendableChooser<Double> delayChooser = new SendableChooser<>();
    private Command defaultCommand = Commands.none();

    private static final Gamepad driverController =
            new Gamepad(DriveControlConstants.DRIVER_CONTROLLER_PORT);
    private static final Gamepad tuningController =
            new Gamepad(DriveControlConstants.TUNING_CONTROLLER_PORT);

    private boolean isGyroConfigured = false;
    private boolean autonHasNoGyroAngle = false;
    private String autonGyroConfiguredFor = "";

    public RobotContainer() {
        configureDefaultCommands();
    }

    /**
     * Updates the simulation state, particularly the gyro. This method should be called from
     * Robot.simulationPeriodic().
     */
    public void updateSimulation() {
        if (!Robot.isSimulation()) {
            return;
        }

        // Check if gyro is using the simulation implementation
        if (gyro.getIO() instanceof frc.robot.subsystems.drive.gyro.GyroSim) {
            frc.robot.subsystems.drive.gyro.GyroSim gyroSim =
                    (frc.robot.subsystems.drive.gyro.GyroSim) gyro.getIO();

            // Get the robot's current angular velocity from the drive subsystem
            // The drive subsystem calculates this from the swerve module states
            double omegaRadPerSec = drive.getRobotRelativeSpeeds().omega;

            // Update the simulated gyro with the angular velocity
            gyroSim.setAngularVelocity(omegaRadPerSec);

            // Integrate to update the heading (20ms = 0.02 seconds)
            gyroSim.update(0.02);
        }
    }

    public void disableSubsystems() {
        drive.disableDriveToPose();
        
    }

    public void configureDefaultCommands() {
        drive.setDefaultCommand(
                drive.driveCommand(
                        () ->
                                -(MathUtil.applyDeadband(
                                        driverController.getLeftY(),
                                        DriveControlConstants.DRIVE_DEADBAND)),
                        () ->
                                -(MathUtil.applyDeadband(
                                        driverController.getLeftX(),
                                        DriveControlConstants.DRIVE_DEADBAND)),
                        () ->
                                -(MathUtil.applyDeadband(
                                        driverController.getRightX(),
                                        DriveControlConstants.DRIVE_DEADBAND)),
                        true,
                        () ->
                                false));
    }

    public Command resetGyroByAuton() {
        return Commands.runOnce(
                        () -> {
                            
                            // red outpost side needs -90, blue outpost needs +90
                            // red depot needs 90, blue depot needs -90
                            // for consistency with current pose names, the gyro degrees in the
                            // command name is for BLUE
                            Command selectedAuton = getAutonomousCommand();
                            String autonName = selectedAuton.getName();
                            autonGyroConfiguredFor = autonName;
                            Angle gyroAngle;
                            boolean isCenterAuton = false;
                            switch (autonName) {
                                case "outpost side to neutral zone and then back and shoot":
                                    gyroAngle = Degrees.of(90);
                                    autonHasNoGyroAngle = false;
                                    break;
                                case "depot side to neutral zone then back and shoot":
                                    gyroAngle = Degrees.of(-90);
                                    autonHasNoGyroAngle = false;
                                    break;
                                case "outpost side to neutral zone with scoop":
                                    gyroAngle = Degrees.of(90);
                                    autonHasNoGyroAngle = false;
                                    break;
                                case "depot side to neutral zone with scoop":
                                    gyroAngle = Degrees.of(-90);
                                    autonHasNoGyroAngle = false;
                                    break;
                                case "move from center and shoot preload":
                                    gyroAngle = Degrees.of(0);
                                    autonHasNoGyroAngle = false;
                                    isCenterAuton = true;
                                    break;
                                case "move from center to depot and shoot":
                                    gyroAngle = Degrees.of(0);
                                    autonHasNoGyroAngle = false;
                                    isCenterAuton = true;
                                    break;
                                case "move from center to depot and shoot no wall scrape":
                                    gyroAngle = Degrees.of(0);
                                    autonHasNoGyroAngle = false;
                                    isCenterAuton = true;
                                    break;
                                default:
                                    gyroAngle = Degrees.of(0);
                                    autonHasNoGyroAngle = true;
                                    break;
                            }
                            
                            gyro.setYaw(gyroAngle);
                            drive.resetOdometryAfterGyro();
                            isGyroConfigured = true;
                        })
                .ignoringDisable(true);
    }


    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
