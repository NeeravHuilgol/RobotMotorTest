// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.


package frc.robot;


import static edu.wpi.first.units.Units.*;


import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;


import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;


import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;


public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    // Spin rate for defense — 4.0 rot/s max
    private double MaxAngularRate = RotationsPerSecond.of(4.0).in(RadiansPerSecond);


    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();


    // Slow mode toggle (Y button): reduces drive and rotation speed
    private boolean m_slowMode = false;
    private double kSlowDriveMultiplierAdjust = 0.25; // adjustable via A/X in slow mode (default 25%)


    // Locked wheel angle — persists after right bumper + joystick use
    private Rotation2d m_lockedWheelAngle = Rotation2d.kZero;


    private final Telemetry logger = new Telemetry(MaxSpeed);


    private final CommandXboxController joystick = new CommandXboxController(0);


    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();


    public RobotContainer() {
        configureBindings();
    }


    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() -> {
                double driveScale = m_slowMode ? kSlowDriveMultiplierAdjust : 1.0;


                double trigger     = joystick.getRightTriggerAxis();
                double leftTrigger = joystick.getLeftTriggerAxis();
                double leftX       = joystick.getLeftX();
                double leftY       = joystick.getLeftY();
                double rightX      = joystick.getRightX();
                double direction   = (leftTrigger > 0.05) ? -1.0 : 1.0;


                // LEFT JOYSTICK — wheel angle follows joystick like a compass (robot-relative)
                if (Math.hypot(leftX, leftY) > 0.1) {
                    m_lockedWheelAngle = new Rotation2d(-leftY, -leftX);
                }


                // Convert locked wheel angle to field-relative by adding robot heading
                Rotation2d robotHeading = drivetrain.getState().Pose.getRotation();
                Rotation2d fieldAngle   = m_lockedWheelAngle.rotateBy(robotHeading);


                // RIGHT JOYSTICK X = spin robot body (works alone or combined with drive)
                double spinRate = (Math.abs(rightX) > 0.05) ? -rightX * MaxAngularRate * driveScale : 0.0;


                if (trigger > 0.05 || leftTrigger > 0.05) {
                    double speed = Math.max(trigger, leftTrigger) * MaxSpeed * driveScale;
                    // Field-relative velocity + optional spin
                    return drive
                        .withVelocityX(fieldAngle.getCos() * speed * direction)
                        .withVelocityY(fieldAngle.getSin() * speed * direction)
                        .withRotationalRate(spinRate);
                } else if (Math.abs(rightX) > 0.05) {
                    // Spin only — no translation
                    return drive
                        .withVelocityX(0)
                        .withVelocityY(0)
                        .withRotationalRate(spinRate);
                } else {
                    return point.withModuleDirection(m_lockedWheelAngle);
                }
            })
        );


        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );


        joystick.b().whileTrue(drivetrain.applyRequest(() -> brake)); // B = brake (X-lock)


        // A: decrease slow drive multiplier by 10% (only in slow mode, min 0%)
        joystick.a().onTrue(drivetrain.runOnce(() -> {
            if (m_slowMode) kSlowDriveMultiplierAdjust = Math.max(0.0, kSlowDriveMultiplierAdjust - 0.10);
        }));
        // X (standalone, not SysId combo): increase slow drive multiplier by 10% (only in slow mode, max 100%)
        joystick.x().and(() -> !joystick.back().getAsBoolean()).onTrue(drivetrain.runOnce(() -> {
            if (m_slowMode) kSlowDriveMultiplierAdjust = Math.min(1.0, kSlowDriveMultiplierAdjust + 0.10);
        }));


        // Y toggles slow mode (25% drive, 50% steering)
        // Y toggles slow mode; resets multiplier to 25% each time slow mode is turned ON
        joystick.y().onTrue(drivetrain.runOnce(() -> {
            m_slowMode = !m_slowMode;
            if (m_slowMode) kSlowDriveMultiplierAdjust = 0.25; // reset to 25% on each slow mode entry
        }));


        // Right bumper alone: point wheels forward (0°)
        // Right bumper + left joystick: point in joystick direction and lock that angle after release
        joystick.rightBumper().whileTrue(drivetrain.applyRequest(() -> {
            double lx = joystick.getLeftX();
            double ly = joystick.getLeftY();
            if (Math.hypot(lx, ly) > 0.05) {
                // Joystick is pushed — update locked angle to joystick direction
                m_lockedWheelAngle = new Rotation2d(-ly, -lx);
            } else {
                // No joystick input — snap to forward
                m_lockedWheelAngle = Rotation2d.kZero;
            }
            return point.withModuleDirection(m_lockedWheelAngle);
        }));
        // After release, hold the locked angle persistently
        joystick.rightBumper().onFalse(drivetrain.runOnce(() -> {}) // no-op to let default command resume with locked angle
            .andThen(drivetrain.applyRequest(() -> point.withModuleDirection(m_lockedWheelAngle))
                .until(() -> joystick.getRightTriggerAxis() > 0.05 || Math.abs(joystick.getLeftX()) > 0.05)));


        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));


        // D-pad Left → snap wheels sideways (90°)
        joystick.povLeft().onTrue(drivetrain.runOnce(() ->
            m_lockedWheelAngle = Rotation2d.fromDegrees(90)
        ));
        // D-pad Down → snap wheels to reverse (180°)
        joystick.povDown().onTrue(drivetrain.runOnce(() ->
            m_lockedWheelAngle = Rotation2d.fromDegrees(180)
        ));


        drivetrain.registerTelemetry(logger::telemeterize);
    }


    public Command getAutonomousCommand() {
        // Simple drive forward auton
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
            // Reset our field centric heading to match the robot
            // facing away from our alliance station wall (0 deg).
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            // Then slowly drive forward (away from us) for 5 seconds.
            drivetrain.applyRequest(() ->
                drive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .withTimeout(5.0),
            // Finally idle for the rest of auton
            drivetrain.applyRequest(() -> idle)
        );
    }
}



