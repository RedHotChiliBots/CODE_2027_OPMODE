// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Utility;

/** Utility (formerly "test") mode. Cancels all running commands when it starts. */
@Utility(name = "Utility")
public class UtilityMode extends PeriodicOpMode {
  private final Robot robot;

  /**
   * Creates the OpMode. Called when it is selected on the Driver Station.
   *
   * @param robot the robot, passed in automatically, giving access to its subsystems
   */
  public UtilityMode(Robot robot) {
    this.robot = robot;
  }

  /** Called once when the robot is enabled. Cancels all running commands. */
  @Override
  public void start() {
    CommandScheduler.getInstance().cancelAll();
  }

  /** Called every robot loop while enabled. Nothing to do yet. */
  @Override
  public void periodic() {}
}
