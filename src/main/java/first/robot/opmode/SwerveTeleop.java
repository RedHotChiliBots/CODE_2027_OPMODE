// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Driver-controlled swerve drive. The driving itself is done by the Chassis default command set up
 * in {@link first.robot.RobotContainer}; the CommandScheduler is run from {@link
 * Robot#robotPeriodic()}.
 */
@Teleop(name = "Swerve Teleop")
public class SwerveTeleop extends PeriodicOpMode {
  private final Robot robot;

  /**
   * Creates the OpMode. Called when it is selected on the Driver Station.
   *
   * @param robot the robot, passed in automatically, giving access to its subsystems
   */
  public SwerveTeleop(Robot robot) {
    this.robot = robot;
  }

  /** Called once when the robot is enabled. Nothing to set up yet. */
  @Override
  public void start() {
    /* Called once when the robot is enabled. */
  }

  /**
   * Called every robot loop while enabled. Nothing to do here: driving is handled by the Chassis
   * default command.
   */
  @Override
  public void periodic() {
    /* Called on every robot period while the robot is enabled. */
  }

  /** Called once when the robot is disabled. Nothing to clean up yet. */
  @Override
  public void end() {
    /* Called when the robot is disabled (after previously being enabled). */
  }
}
