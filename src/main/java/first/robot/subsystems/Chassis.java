
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;

import com.studica.frc.Navx;

// import org.wpilib.hardware.hal.SimDevice;  //TODO Add Simulation
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
// import org.wpilib.math.kinematics.SwerveDriveOdometry;  //TODO Remove Odometry
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
// import org.wpilib.math.system.DCMotor; //TODO Add Simulation
import org.wpilib.math.util.Units;
import org.wpilib.util.WPIUtilJNI;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.hardware.power.PowerDistribution;
// import org.wpilib.ADXRS450_Gyro; //TODO Add Simulation
//import org.wpilib.ADIS16470_IMU;
//import org.wpilib.driverstation.Alliance;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
// import org.wpilib.simulation.ADXRS450_GyroSim; //TODO Add Simulation
import org.wpilib.telemetry.Telemetry;
import org.wpilib.framework.RobotBase;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.command2.SubsystemBase;
import first.robot.Constants.CANIdConstants;
import first.robot.Constants.ChassisConstants;
import first.utils.SwerveUtils;

/**
 * The swerve drive base: four MAXSwerve modules, a NavX3 gyro and a pose estimator. Also publishes
 * the robot pose for Elastic and provides a simple model for driving in simulation.
 */
public class Chassis extends SubsystemBase {
  // Create MAXSwerveModules
  private final MAXSwerveModule m_frontLeft = new MAXSwerveModule(
      CANIdConstants.kFrontLeftDrivingCanId,
      CANIdConstants.kFrontLeftTurningCanId,
      ChassisConstants.kFrontLeftChassisAngularOffset);

  private final MAXSwerveModule m_frontRight = new MAXSwerveModule(
      CANIdConstants.kFrontRightDrivingCanId,
      CANIdConstants.kFrontRightTurningCanId,
      ChassisConstants.kFrontRightChassisAngularOffset);

  private final MAXSwerveModule m_rearLeft = new MAXSwerveModule(
      CANIdConstants.kRearLeftDrivingCanId,
      CANIdConstants.kRearLeftTurningCanId,
      ChassisConstants.kBackLeftChassisAngularOffset);

  private final MAXSwerveModule m_rearRight = new MAXSwerveModule(
      CANIdConstants.kRearRightDrivingCanId,
      CANIdConstants.kRearRightTurningCanId,
      ChassisConstants.kBackRightChassisAngularOffset);

  // ==============================================================
  // NavX3 IMU (SystemCore has no MXP port: the NavX3 connects over USB or CAN)
  private Navx navx = null;

  // Last heading the NavX reported, used while it is not streaming
  private Rotation2d lastHeading = Rotation2d.ZERO;

  // Simulation: heading integrated from the commanded rotation rate (the NavX
  // reports nothing in simulation)
  private Rotation2d simHeading = Rotation2d.ZERO;

  // Robot position on the field, shown by Elastic's Field widget at /Telemetry/Field.
  //
  // Why this doesn't use the Field2d class:
  // In WPILib 2027, Field2d is published with Telemetry.log("Field", field), and it sends the
  // robot pose as a "struct:Pose2d[]" topic. Elastic 2027.0.0-alpha9 (bundled with WPILib
  // 2027 alpha 7) does not decode that format: the Field widget shows the field and a robot,
  // but the robot stays at its default spot even though the pose topic is updating.
  //
  // So the field is published by hand in the classic Field2d layout, which Elastic reads:
  //   /Telemetry/Field/.type = "Field2d"  (tells Elastic to use the Field widget)
  //   /Telemetry/Field/Robot = [x meters, y meters, heading degrees]  (double[])
  // Other field objects (e.g. a trajectory) would be added the same way, as more double[]
  // topics under /Telemetry/Field, each holding x, y, degrees for every pose.
  //
  // TODO: once Elastic reads struct:Pose2d[], go back to Field2d:
  //   private final Field2d field = new Field2d();
  //   ... in periodic(): field.setRobotPose(currPose); Telemetry.log("Field", field);
  private final StringPublisher fieldTypePub;
  private final DoubleArrayPublisher fieldRobotPub;

  private double pitchOffset = 0.0;
  private double rollOffset = 0.0;

  private PowerDistribution pdh = new PowerDistribution(CANIdConstants.kCanBus, CANIdConstants.kPDHCanID, ModuleType.REV);

  // The gyro sensor
  // private final ADIS16470_IMU m_gyro = new ADIS16470_IMU();

  // Slew rate filter variables for controlling lateral acceleration
  private double m_currentRotation = 0.0;
  private double m_currentTranslationDir = 0.0;
  private double m_currentTranslationMag = 0.0;

  private SlewRateLimiter m_magLimiter = new SlewRateLimiter(ChassisConstants.kMagnitudeSlewRate);
  private SlewRateLimiter m_rotLimiter = new SlewRateLimiter(ChassisConstants.kRotationalSlewRate);
  private double m_prevTime = WPIUtilJNI.now() * 1e-6;

  SwerveDrivePoseEstimator poseEstimator = null;

  // private final SwerveDriveSim swerveDriveSim; //TODO Add Simulation

  // private final ADXRS450_GyroSim gyroSim;
  // private final SimDevice gyroSim;

  private boolean calcPitch = false;
  private int cntPitch = 0;
  private double pitch = 0.0;
  private double totPitch = 0.0;
  private double maxPitch = 0.0;
  private double minPitch = 0.0;
  private double avgPitch = 0.0;

  private Pose2d origPose = null;
  private Pose2d currPose = null;


  /**
   * Creates the chassis: sets up the four swerve modules, the PDH, the NavX3 and the pose
   * estimator, zeroes the gyro, and starts publishing the field for Elastic.
   */
  public Chassis() {
    System.out.println("+++++ Starting Chassis Constructor +++++");

    // Field widget for Elastic: a ".type" of Field2d plus the robot pose array
    var nt = NetworkTableInstance.getDefault();
    fieldTypePub = nt.getStringTopic("/Telemetry/Field/.type").publish();
    fieldTypePub.set("Field2d");
    fieldRobotPub = nt.getDoubleArrayTopic("/Telemetry/Field/Robot").publish();

    // ==============================================================
    // Initialize Rev PDH
    pdh.clearStickyFaults();

    // ==============================================================
    // Initialize NavX3 on any SystemCore USB port at 100 Hz.
    // For CAN instead: new Navx(canId, CANIdConstants.kCanBus, 100)
    try {
      navx = Navx.usb(100);
    } catch (RuntimeException ex) {
      DriverStationErrors.reportError("Error instantiating navX-MXP:  " + ex.getMessage(), true);
    }

    // The robot pose estimator for tracking swerve odometry and applying vision
    // corrections.
    poseEstimator = new SwerveDrivePoseEstimator(
        ChassisConstants.kDriveKinematics,
        getRotation2d(),
        getModulePositions(),
        new Pose2d(),
        VecBuilder.fill(0.05, 0.05, Units.degreesToRadians(5)),
        VecBuilder.fill(0.5, 0.5, Units.degreesToRadians(30)));

    zeroYaw();
    getPose().getRotation().getDegrees();
    resetPose(getPose());

    origPose = getPose();
    double[] origPoseArray = new double[] { origPose.getX(), origPose.getY(), origPose.getRotation().getDegrees() };
    Telemetry.log("pose/orig", origPoseArray);

    setChannelOff();

    pitchOffset = Math.toRadians(-getPitch());
    rollOffset = Math.toRadians(-getRoll());

    System.out.println("----- Ending Chassis Constructor -----");
  }

  /**
   * Runs every robot loop (called by the CommandScheduler). Updates the pose estimate, publishes
   * the pose for Elastic's Field widget, tracks pitch statistics when enabled with
   * {@link #setCalcPitch(boolean)}, and logs gyro telemetry under {@code Chassis/}.
   */
  @Override
  public void periodic() {
    updateOdometry();
  
    currPose = getPose();
    double[] currPoseArray = new double[] { currPose.getX(), currPose.getY(), currPose.getRotation().getDegrees() };
    Telemetry.log("pose/curr", currPoseArray);

    fieldRobotPub.set(new double[] {
        currPose.getX(), currPose.getY(), currPose.getRotation().getDegrees() });

    if (calcPitch) {
      pitch = navx.getPitch().map(a -> a.in(Degrees)).orElse(pitch);
      totPitch += pitch;
      cntPitch += 1;
      avgPitch = totPitch / cntPitch;
      if (pitch > maxPitch)
        maxPitch = pitch;
      if (pitch < minPitch)
        minPitch = pitch;
    }

    Telemetry.log("Chassis/Angle", getAngle());
    Telemetry.log("Chassis/Yaw", getYaw());
    Telemetry.log("Chassis/Pitch", getPitch());
    Telemetry.log("Chassis/Roll", getRoll());
    Telemetry.log("Chassis/Rotation2d", getRotation2d().getDegrees());
    Telemetry.log("Chassis/NavxConnected", navx != null && navx.isConnected());

    // Add Swerve Drive to SmartDashboard
    // SwerveModuleVelocity[] currentStates = new SwerveModuleVelocity[4];

    // currentStates[0] = m_frontLeft.getState();
    // currentStates[1] = m_frontRight.getState();
    // currentStates[2] = m_rearLeft.getState();
    // currentStates[3] = m_rearRight.getState();

    // double[] stateAdv = new double[8];

    // for (int i = 0; i < 4; i++) {
    // stateAdv[2 * i] = currentStates[i].angle.getDegrees();
    // stateAdv[2 * i + 1] = currentStates[i].velocity;
    // }

    // Telemetry.log("swerve/status", stateAdv);
    // SmartDashboard.putNumber("swerve/velocity-rpm", m_frontLeft.getDriveVel());
    // SmartDashboard.putNumber("swerve/posfactorC",
    // SwerveModuleConstants.kDrivingEncoderPositionFactor);
    // SmartDashboard.putNumber("swerve/velfactorC",
    // SwerveModuleConstants.kDrivingEncoderVelocityFactor);
    // SmartDashboard.putNumber("swerve/posfactorE",
    // m_frontLeft.getDrivePosFactor());
    // SmartDashboard.putNumber("swerve/velfactorE",
    // m_frontLeft.getDriveVelFactor());
    // SmartDashboard.putBoolean("pdh/channel", pdh.getSwitchableChannel());
  }

  /**
   * Runs every robot loop in simulation only. Advances each simulated swerve module and turns the
   * simulated gyro by the chassis rotation rate, since the SPARKs and NavX report nothing in
   * simulation.
   */
  @Override
  public void simulationPeriodic() {
    double dt = 0.02; // robot loop period

    m_frontLeft.simulationUpdate(dt);
    m_frontRight.simulationUpdate(dt);
    m_rearLeft.simulationUpdate(dt);
    m_rearRight.simulationUpdate(dt);

    // Turn the simulated gyro by the chassis rotation the modules are producing
    ChassisVelocities velocities = getRobotRelativeSpeeds();
    simHeading = simHeading.plus(Rotation2d.fromRadians(velocities.omega * dt));
  }

  /** Updates the field relative position of the robot. */
  public void updateOdometry() {
    poseEstimator.update(
        getRotation2d(),
        getModulePositions());
  }

  /**
   * Turns pitch tracking on or off. While on, {@link #periodic()} reads the NavX pitch each loop
   * and updates the minimum, maximum and average pitch.
   *
   * @param p true to track pitch, false to stop
   */
  public void setCalcPitch(boolean p) {
    calcPitch = p;
  }

  /**
   * Returns whether pitch tracking is on.
   *
   * @return true if pitch is being tracked
   * @see #setCalcPitch(boolean)
   */
  public boolean isCalcPitch() {
    return calcPitch;
  }

  // public double getPitch() {
  // return Math.toDegrees(SwerveUtils.WrapAngle(Math.toRadians(ahrs.getPitch()) +
  // pitchOffset));
  // }

  /**
   * Returns the robot pitch, corrected by the offset measured at startup. The underlying reading is
   * only refreshed while pitch tracking is on ({@link #setCalcPitch(boolean)}).
   *
   * @return pitch in degrees
   */
  public double getPitch() {
    return pitch + Math.toDegrees(pitchOffset);
  }

  /**
   * Returns the lowest pitch seen while pitch tracking was on.
   *
   * @return minimum pitch in degrees
   */
  public double getMinPitch() {
    return minPitch;
  }

  /**
   * Returns the highest pitch seen while pitch tracking was on.
   *
   * @return maximum pitch in degrees
   */
  public double getMaxPitch() {
    return maxPitch;
  }

  /**
   * Returns the average pitch over all loops while pitch tracking was on.
   *
   * @return average pitch in degrees
   */
  public double getAvgPitch() {
    return avgPitch;
  }

  /** Turns on the PDH's switchable channel. */
  public void setChannelOn() {
    pdh.setSwitchableChannel(true);
  }

  /** Turns off the PDH's switchable channel. */
  public void setChannelOff() {
    pdh.setSwitchableChannel(false);
  }

  /**
   * Gets the distance travelled and angle of each swerve module.
   *
   * @return module positions in kinematics order: front left, front right, rear left, rear right
   */
  public SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        m_frontLeft.getPosition(),
        m_frontRight.getPosition(),
        m_rearLeft.getPosition(),
        m_rearRight.getPosition()
    };
  }

  /**
   * Corrects the pose estimate with a pose measured by vision, using the default vision standard
   * deviations. See {@link SwerveDrivePoseEstimator#addVisionMeasurement(Pose2d, double)}.
   *
   * @param visionMeasurement robot pose on the field measured by vision
   * @param timestampSeconds when the measurement was taken, in seconds
   */
  public void addVisionMeasurement(Pose2d visionMeasurement, double timestampSeconds) {
    poseEstimator.addVisionMeasurement(visionMeasurement, timestampSeconds);
  }

  /**
   * Corrects the pose estimate with a pose measured by vision, with given standard deviations. See
   * {@link SwerveDrivePoseEstimator#addVisionMeasurement(Pose2d, double, Matrix)}.
   *
   * @param visionMeasurement robot pose on the field measured by vision
   * @param timestampSeconds when the measurement was taken, in seconds
   * @param stdDevs standard deviations of the measurement (x meters, y meters, heading radians);
   *     larger values trust the measurement less
   */
  public void addVisionMeasurement(
      Pose2d visionMeasurement, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    poseEstimator.addVisionMeasurement(visionMeasurement, timestampSeconds, stdDevs);
  }

  /**
   * Resets the estimated pose of the swerve drive on the field.
   *
   * @param pose new robot pose
   * @param resetSimPose currently unused; kept for a future simulation that tracks its own pose
   */
  public void resetPose(Pose2d pose, boolean resetSimPose) { 
    poseEstimator.resetPosition(getRotation2d(), getModulePositions(), pose);
  }

  /**
   * Resets the estimated pose of the swerve drive on the field.
   *
   * @param pose new robot pose
   */
  public void resetPose(Pose2d pose) {
    resetPose(pose, false);
  }

  /**
   * Gets the estimated pose of the swerve drive on the field.
   *
   * @return the estimated pose (meters and heading)
   */
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /**
   * Gets the raw NavX yaw. This may not match the field heading.
   *
   * @return yaw in degrees, typically -180 to 180, or 0 if the NavX isn't available
   */
  public double getYaw() {
    return navx == null ? 0.0 : navx.getYaw().map(a -> a.in(Degrees)).orElse(0.0);
  }

  /**
   * Gets the robot roll, corrected by the offset measured at startup.
   *
   * @return roll in degrees, or the startup offset alone if the NavX isn't available
   */
  public double getRoll() {
    double roll = navx == null ? 0.0 : navx.getRoll().map(a -> a.in(Degrees)).orElse(0.0);
    return Math.toDegrees(SwerveUtils.WrapAngle(Math.toRadians(-roll) + rollOffset));
  }

  /**
   * Gets the robot heading, counterclockwise positive. In simulation this is the simulated heading.
   * On the robot it holds the last NavX reading if the NavX stops streaming.
   *
   * @return the robot heading
   */
  public Rotation2d getRotation2d() {
    if (RobotBase.isSimulation()) {
      return simHeading;
    }
    if (navx != null) {
      navx.getRotation2d().ifPresent(r -> lastHeading = r);
    }
    return lastHeading;
  }

  /**
   * Gets the continuous NavX heading, which does not wrap at +/-180 degrees.
   *
   * @return heading in degrees, or 0 if the NavX isn't available
   */
  public double getAngle() {
    return navx == null ? 0.0 : navx.getAngle().map(a -> a.in(Degrees)).orElse(0.0);
  }

  /**
   * Returns the currently-estimated pose of the robot.
   *
   * @return The pose.
   */
  // public Pose2d getPose() { //TODO Remove Odometry
  // return m_odometry.getPoseMeters();
  // }

  /**
   * Resets the odometry to the specified pose.
   *
   * @param pose The pose to which to set the odometry.
   */
  // public void resetPose(Pose2d pose) { //TODO Remove Odometry
  // m_odometry.resetPosition(
  // Rotation2d.fromDegrees(-ahrs.getAngle()),
  // new SwerveModulePosition[] {
  // m_frontLeft.getPosition(),
  // m_frontRight.getPosition(),
  // m_rearLeft.getPosition(),
  // m_rearRight.getPosition()
  // },
  // pose);
  // }

  /**
   * Gets the chassis velocity, computed from the current state of the four modules.
   *
   * @return robot-relative velocity (vx and vy in meters per second, omega in radians per second)
   */
  public ChassisVelocities getRobotRelativeSpeeds() {
    // Convert module states to chassis speeds
    ChassisVelocities chassisSpeeds = ChassisConstants.kDriveKinematics.toChassisVelocities(
        m_frontLeft.getState(), m_frontRight.getState(), m_rearLeft.getState(), m_rearRight.getState());

    return chassisSpeeds;
  }

  /**
   * Drives the robot at a robot-relative velocity. Wheel speeds are scaled down if any module would
   * exceed the maximum speed.
   *
   * @param chassisSpeeds robot-relative velocity (vx and vy in meters per second, omega in radians
   *     per second)
   */
  public void driveRobotRelative(ChassisVelocities chassisSpeeds) {
    var swerveModuleStates = SwerveDriveKinematics.desaturateWheelVelocities(
        ChassisConstants.kDriveKinematics.toSwerveModuleVelocities(chassisSpeeds),
        ChassisConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_rearLeft.setDesiredState(swerveModuleStates[2]);
    m_rearRight.setDesiredState(swerveModuleStates[3]);
  }

  private boolean flipPath = false;

  /**
   * Sets whether paths should be flipped, for example for the red alliance side of the field.
   *
   * @param fp true to flip paths
   */
  public void setFlipPath(boolean fp) {
    flipPath = fp;
  }

  /**
   * Returns whether paths should be flipped.
   *
   * @return true if paths are flipped
   * @see #setFlipPath(boolean)
   */
  public boolean getFlipPath() {
    return flipPath;
  }

  /**
   * Drives the robot from joystick-style inputs. Each input is a fraction of full speed and is
   * scaled by the chassis maximum speed and maximum angular speed.
   *
   * @param xSpeed        Forward speed, -1 to 1 (positive is forward).
   * @param ySpeed        Sideways speed, -1 to 1 (positive is left).
   * @param rot           Rotation rate, -1 to 1 (positive is counterclockwise).
   * @param fieldRelative Whether the provided x and y speeds are relative to the
   *                      field.
   * @param rateLimit     Whether to enable rate limiting for smoother control.
   */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative, boolean rateLimit) {

    double xSpeedCommanded;
    double ySpeedCommanded;

    if (rateLimit) {
      // Convert XY to polar for rate limiting
      double inputTranslationDir = Math.atan2(ySpeed, xSpeed);
      double inputTranslationMag = Math.sqrt(Math.pow(xSpeed, 2) + Math.pow(ySpeed, 2));

      // Calculate the direction slew rate based on an estimate of the lateral
      // acceleration
      double directionSlewRate;
      if (m_currentTranslationMag != 0.0) {
        directionSlewRate = Math.abs(ChassisConstants.kDirectionSlewRate / m_currentTranslationMag);
      } else {
        directionSlewRate = 500.0; // some high number that means the slew rate is effectively instantaneous
      }

      double currentTime = WPIUtilJNI.now() * 1e-6;
      double elapsedTime = currentTime - m_prevTime;
      double angleDif = SwerveUtils.AngleDifference(inputTranslationDir, m_currentTranslationDir);
      if (angleDif < 0.45 * Math.PI) {
        m_currentTranslationDir = SwerveUtils.StepTowardsCircular(m_currentTranslationDir, inputTranslationDir,
            directionSlewRate * elapsedTime);
        m_currentTranslationMag = m_magLimiter.calculate(inputTranslationMag);
      } else if (angleDif > 0.85 * Math.PI) {
        if (m_currentTranslationMag > 1e-4) { // some small number to avoid floating-point errors with equality checking
          // keep currentTranslationDir unchanged
          m_currentTranslationMag = m_magLimiter.calculate(0.0);
        } else {
          m_currentTranslationDir = SwerveUtils.WrapAngle(m_currentTranslationDir + Math.PI);
          m_currentTranslationMag = m_magLimiter.calculate(inputTranslationMag);
        }
      } else {
        m_currentTranslationDir = SwerveUtils.StepTowardsCircular(m_currentTranslationDir, inputTranslationDir,
            directionSlewRate * elapsedTime);
        m_currentTranslationMag = m_magLimiter.calculate(0.0);
      }
      m_prevTime = currentTime;

      xSpeedCommanded = m_currentTranslationMag * Math.cos(m_currentTranslationDir);
      ySpeedCommanded = m_currentTranslationMag * Math.sin(m_currentTranslationDir);
      m_currentRotation = m_rotLimiter.calculate(rot);

    } else {
      xSpeedCommanded = xSpeed;
      ySpeedCommanded = ySpeed;
      m_currentRotation = rot;
    }

    // Convert the commanded speeds into the correct units for the drivetrain
    double xSpeedDelivered = xSpeedCommanded * ChassisConstants.kMaxSpeedMetersPerSecond;
    double ySpeedDelivered = ySpeedCommanded * ChassisConstants.kMaxSpeedMetersPerSecond;
    double rotDelivered = m_currentRotation * ChassisConstants.kMaxAngularSpeed;

    var chassisVelocities = new ChassisVelocities(xSpeedDelivered, ySpeedDelivered, rotDelivered);
    if (fieldRelative) {
      chassisVelocities = chassisVelocities.toRobotRelative(getRotation2d());
    }
    var swerveModuleStates = SwerveDriveKinematics.desaturateWheelVelocities(
        ChassisConstants.kDriveKinematics.toSwerveModuleVelocities(chassisVelocities),
        ChassisConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(swerveModuleStates[0]);
    m_frontRight.setDesiredState(swerveModuleStates[1]);
    m_rearLeft.setDesiredState(swerveModuleStates[2]);
    m_rearRight.setDesiredState(swerveModuleStates[3]);
  }

  /**
   * Sets the wheels into an X formation to prevent movement.
   */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
  }

  /**
   * Stops wheels.
   */
  public void stopChassis() {
    m_frontLeft.setDesiredState(new SwerveModuleVelocity(0, m_frontLeft.getState().angle));
    m_frontRight.setDesiredState(new SwerveModuleVelocity(0, m_frontRight.getState().angle));
    m_rearLeft.setDesiredState(new SwerveModuleVelocity(0, m_rearLeft.getState().angle));
    m_rearRight.setDesiredState(new SwerveModuleVelocity(0, m_rearRight.getState().angle));
  }

  /**
   * Sets the speed and angle of each swerve module. Wheel speeds are scaled down if any module
   * would exceed the maximum speed.
   *
   * @param states desired module velocities in kinematics order: front left, front right, rear
   *     left, rear right
   */
  public void setModuleStates(SwerveModuleVelocity[] states) {
    var desiredStates = SwerveDriveKinematics.desaturateWheelVelocities(
        states, ChassisConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(desiredStates[0]);
    m_frontRight.setDesiredState(desiredStates[1]);
    m_rearLeft.setDesiredState(desiredStates[2]);
    m_rearRight.setDesiredState(desiredStates[3]);
  }

  /** Resets the drive encoders to currently read a position of 0. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Zeroes the heading of the robot. */
  public void zeroYaw() {
    simHeading = Rotation2d.ZERO;
    if (navx != null) {
      navx.resetYaw();
    }
  }

  /**
   * Returns the turn rate of the robot.
   *
   * @return The turn rate of the robot, in degrees per second
   */
  public double getTurnRate() {
    double rate = navx == null ? 0.0
        : navx.getAngularVelocity().map(w -> w.z().in(DegreesPerSecond)).orElse(0.0);
    return rate * (ChassisConstants.kGyroReversed ? -1.0 : 1.0);
  }
}
