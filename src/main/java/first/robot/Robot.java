// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.OpModeRobot;

/**
 * The methods in this class are called automatically as described in the OpModeRobot documentation.
 * OpMode classes anywhere in the package (or sub-packages) where this class is located are
 * automatically registered to display in the Driver Station. If you change the name of this class
 * or the package after creating this project, you must also update the Main.java file in the
 * project.
 *
 * <p>Mode-specific behavior (what used to be autonomousInit/teleopInit/etc. in TimedRobot) now
 * lives in the OpMode classes in {@link first.robot.opmode}.
 */
public class Robot extends OpModeRobot {
  private final RobotContainer m_robotContainer;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    // Instantiate our RobotContainer. This will perform all our button bindings and set up the
    // default commands for our subsystems.
    m_robotContainer = new RobotContainer();
  }

  /**
   * Gives OpModes access to the subsystems, controllers and commands.
   *
   * @return the robot container
   */
  public RobotContainer getContainer() {
    return m_robotContainer;
  }

  /**
   * This function is called every robot period, no matter the mode or whether an OpMode is
   * selected. Use this for items like diagnostics that you want ran all the time.
   */
  @Override
  public void robotPeriodic() {
    // Runs the Scheduler. This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods. This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();
  }

  /** This function is called exactly once when the DS first connects. */
  @Override
  public void driverStationConnected() {}

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {}

  /** This function is called periodically while the robot is disabled, whatever OpMode is selected. */
  @Override
  public void disabledPeriodic() {}

  /**
   * This function is called periodically anytime when no opmode is selected, including when the
   * Driver Station is disconnected.
   */
  @Override
  public void nonePeriodic() {}
}
