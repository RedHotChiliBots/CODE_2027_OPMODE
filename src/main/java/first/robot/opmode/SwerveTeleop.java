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

  /** The Robot instance is passed into the opmode via the constructor. */
  public SwerveTeleop(Robot robot) {
    this.robot = robot;
  }

  @Override
  public void start() {
    /* Called once when the robot is enabled. */
  }

  @Override
  public void periodic() {
    /* Called on every robot period while the robot is enabled. */
  }

  @Override
  public void end() {
    /* Called when the robot is disabled (after previously being enabled). */
  }
}
