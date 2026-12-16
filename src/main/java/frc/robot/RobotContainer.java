// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.filter.SlewRateLimiter;
import com.pathplanner.lib.auto.AutoBuilder;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.pivotSubsystem;

public class RobotContainer {
    private double MaxSpeed = 0.30 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.6).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity 0.75

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage) // Use open-loop control for drive motors
            .withSteerRequestType(SteerRequestType.MotionMagicExpo); // Profiled steer control (smooth, quieter)
    /* Robot-oriented driving: stick forward = the way the robot is facing. Toggle with right bumper. */
    private final SwerveRequest.RobotCentric driveRobotOriented = new SwerveRequest.RobotCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
            .withSteerRequestType(SteerRequestType.MotionMagicExpo);
    private boolean robotOriented = false;
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt()
            .withSteerRequestType(SteerRequestType.MotionMagicExpo);
    // Smooths the rotation stick so a sudden full-stick snap isn't a step input to all 4 modules.
    // Units: stick-range per second (3.0 = 0 -> full in ~0.33 s). Lower = smoother/quieter.
    private final SlewRateLimiter rotLimiter = new SlewRateLimiter(3.0);

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);
    private final XboxController controller = new XboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public final pivotSubsystem pivot = new pivotSubsystem(10, 12, 9, 11, 18);

    /* Pick an auto from the dashboard; lists every auto saved in the PathPlanner app */
    private final SendableChooser<Command> autoChooser;

    public RobotContainer() {
        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Mode", autoChooser);

        applySteerMotionMagic();
        configureBindings();
    }

    /**
     * Re-applies the Motion Magic Expo profile to every steer motor after the drivetrain is built.
     * The CTRE swerve module setup can overwrite Motion Magic values placed in the initial configs,
     * so this guarantees our values from TunerConstants are the ones actually on the motors.
     */
    private void applySteerMotionMagic() {
        for (var module : drivetrain.getModules()) {
            module.getSteerMotor().getConfigurator().apply(TunerConstants.kSteerMotionMagic);
        }
    }

    /**
     * Right stick left/right. Linux driver stations (OpenDS) number the Xbox axes differently
     * than Windows: there, right X is raw axis 3 instead of 4 (4 is right stick up/down).
     */
    private double rightX() {
        if (edu.wpi.first.wpilibj.DriverStation.getJoystickName(0).contains("Generic X-Box pad")) {
            return joystick.getHID().getRawAxis(3);
        }
        return joystick.getRightX();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() -> robotOriented
                ? driveRobotOriented.withVelocityX(joystick.getLeftY() * MaxSpeed)
                    .withVelocityY(joystick.getLeftX() * MaxSpeed)
                    .withRotationalRate(-rightX() * MaxAngularRate)
                : drive.withVelocityX(joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-rightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        // joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        // joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        // joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        // joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        // Toggle robot-oriented / field-oriented driving on right bumper press.
        SmartDashboard.putBoolean("Robot Oriented", robotOriented);
        joystick.rightBumper().onTrue(Commands.runOnce(() -> {
            robotOriented = !robotOriented;
            SmartDashboard.putBoolean("Robot Oriented", robotOriented);
        }));

        // Pivot: Y = bottom (0 deg), X = top (140 deg), Start = up 10 deg, Back = down 10 deg.
        new JoystickButton(controller, XboxController.Button.kY.value).onTrue(new InstantCommand(() -> pivot.setAngle(pivotSubsystem.kMinDegrees)));
        new JoystickButton(controller, XboxController.Button.kX.value).onTrue(new InstantCommand(() -> pivot.setAngle(pivotSubsystem.kMaxDegrees)));
        new JoystickButton(controller, XboxController.Button.kStart.value).onTrue(new InstantCommand(() -> pivot.nudge(10)));
        new JoystickButton(controller, XboxController.Button.kBack.value).onTrue(new InstantCommand(() -> pivot.nudge(-10)));


        // Telemetry off: too heavy for our roboRIO 1, caused growing teleop lag
        // drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        /* Run the auto selected on the dashboard */
        return autoChooser.getSelected();
    }
}
