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

  /** The Robot instance is passed into the opmode via the constructor. */
  public UtilityMode(Robot robot) {
    this.robot = robot;
  }

  @Override
  public void start() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void periodic() {}
}
