// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.Trajectory;
import org.wpilib.math.trajectory.TrajectoryConfig;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectoryGenerator;
import org.wpilib.driverstation.XboxController;
import org.wpilib.system.Timer;
import first.robot.Constants.AutoConstants;
import first.robot.Constants.ChassisConstants;
import first.robot.Constants.DriveConstants;
import first.robot.Constants.OIConstants;
import first.robot.subsystems.Chassis;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.FunctionalCommand;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.button.JoystickButton;
import java.util.List;

/*
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems
  private final Chassis m_robotDrive = new Chassis();

  // The driver's controller
  XboxController m_driverController = new XboxController(OIConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the button bindings
    configureButtonBindings();

    // Configure default commands
    m_robotDrive.setDefaultCommand(
        // The left stick controls translation of the robot.
        // Turning is controlled by the X axis of the right stick.
        new RunCommand(
            () ->
                m_robotDrive.drive(
                    // Multiply by max speed to map the joystick unitless inputs to actual units.
                    // This will map the [-1, 1] to [max speed backwards, max speed forwards],
                    // converting them to actual units.
                    m_driverController.getLeftY() * ChassisConstants.kMaxSpeedMetersPerSecond,
                    m_driverController.getLeftX() * ChassisConstants.kMaxSpeedMetersPerSecond,
                    m_driverController.getRightX()
                        * ChassisConstants.kMaxAngularSpeed,    //kMaxModuleAngularSpeedRadiansPerSecond,
                    false, 
                    false),
            m_robotDrive));
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link org.wpilib.driverstation.GenericHID} or one of its subclasses ({@link
   * org.wpilib.driverstation.Joystick} or {@link XboxController}), and then calling passing it to a
   * {@link JoystickButton}.
   */
  private void configureButtonBindings() {}

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // Create config for trajectory
    TrajectoryConfig config =
        new TrajectoryConfig(
                AutoConstants.kMaxSpeedMetersPerSecond,
                AutoConstants.kMaxAccelerationMetersPerSecondSquared)
            // Add kinematics to ensure max speed is actually obeyed
            .setKinematics(DriveConstants.kDriveKinematics);

    // An example trajectory to follow. All units in meters.
    var exampleTrajectory =
        DrivetrainSplineTrajectoryGenerator.generate(
            // Start at the origin facing the +X direction
            Pose2d.ZERO,
            // Pass through these two interior waypoints, making an 's' curve path
            List.of(new Translation2d(1, 1), new Translation2d(2, -1)),
            // End 3 meters straight ahead of where we started, facing forward
            new Pose2d(3, 0, Rotation2d.ZERO),
            config);

    Command swerveControllerCommand = followTrajectory(exampleTrajectory);

    // Reset odometry to the initial pose of the trajectory, run path following
    // command, then stop at the end.
    return Commands.sequence(
//        new InstantCommand(() -> m_robotDrive.resetOdometry(exampleTrajectory.getInitialPose())),
        swerveControllerCommand,
        new InstantCommand(() -> m_robotDrive.drive(0, 0, 0, false, false)));
  }

  /**
   * Follows a trajectory with the swerve drive. WPILib 2027 removed SwerveControllerCommand and
   * HolonomicDriveController, so this does the same job: it drives the trajectory's field-relative
   * velocity, corrects x and y position error with PID, and turns to the trajectory's final heading
   * with a profiled PID controller.
   *
   * @param trajectory the trajectory to follow, in field coordinates
   * @return a command that follows the trajectory and ends when its duration has elapsed
   */
  private Command followTrajectory(Trajectory<? extends HolonomicSample> trajectory) {
    var xController = new PIDController(AutoConstants.kPXController, 0, 0);
    var yController = new PIDController(AutoConstants.kPYController, 0, 0);
    var thetaController =
        new ProfiledPIDController(
            AutoConstants.kPThetaController, 0, 0, AutoConstants.kThetaControllerConstraints);
    thetaController.enableContinuousInput(-Math.PI, Math.PI);

    // Like SwerveControllerCommand, aim for the heading of the trajectory's last pose.
    Rotation2d desiredHeading = trajectory.end().pose.getRotation();
    var timer = new Timer();

    return new FunctionalCommand(
        () -> {
          timer.restart();
          xController.reset();
          yController.reset();
          thetaController.reset(m_robotDrive.getPose().getRotation().getRadians());
        },
        () -> {
          HolonomicSample sample = trajectory.sampleAt(timer.get());
          Pose2d pose = m_robotDrive.getPose();

          // Field-relative feedforward from the trajectory plus position feedback
          double vx = sample.velocity.vx + xController.calculate(pose.getX(), sample.pose.getX());
          double vy = sample.velocity.vy + yController.calculate(pose.getY(), sample.pose.getY());
          double omega =
              thetaController.calculate(
                  pose.getRotation().getRadians(), desiredHeading.getRadians());

          var robotRelative = new ChassisVelocities(vx, vy, omega).toRobotRelative(pose.getRotation());
          m_robotDrive.setModuleStates(
              DriveConstants.kDriveKinematics.toSwerveModuleVelocities(robotRelative));
        },
        interrupted -> timer.stop(),
        () -> timer.hasElapsed(trajectory.duration()),
        m_robotDrive);
  }
}
