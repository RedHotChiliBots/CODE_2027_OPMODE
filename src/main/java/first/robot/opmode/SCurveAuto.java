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

  /**
   * Creates the OpMode. Called when it is selected on the Driver Station.
   *
   * @param robot the robot, passed in automatically, giving access to its subsystems
   */
  public SCurveAuto(Robot robot) {
    this.robot = robot;
  }

  /** Called once when the robot is enabled. Schedules the S-curve trajectory command. */
  @Override
  public void start() {
    m_autonomousCommand = robot.getContainer().getAutonomousCommand();
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  /**
   * Called every robot loop while enabled. Nothing to do here: the CommandScheduler, run from
   * {@link Robot#robotPeriodic()}, runs the trajectory command.
   */
  @Override
  public void periodic() {}

  /** Called once when the robot is disabled. Cancels the trajectory command if it is still running. */
  @Override
  public void end() {
    // Stop the autonomous command when the robot is disabled, so it does not carry over.
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }
}
