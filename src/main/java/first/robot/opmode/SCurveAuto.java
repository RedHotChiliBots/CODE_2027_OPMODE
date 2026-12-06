// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/** Follows the example S-curve trajectory from {@link first.robot.RobotContainer}. */
@Autonomous(name = "S-Curve Auto")
public class SCurveAuto extends PeriodicOpMode {
  private final Robot robot;
  private Command m_autonomousCommand;

  /** The Robot instance is passed into the opmode via the constructor. */
  public SCurveAuto(Robot robot) {
    this.robot = robot;
  }

  @Override
  public void start() {
    m_autonomousCommand = robot.getContainer().getAutonomousCommand();
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void periodic() {}

  @Override
  public void end() {
    // Stop the autonomous command when the robot is disabled, so it does not carry over.
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }
}
