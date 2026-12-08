// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  private Constants() {}

  /**
   * Drivetrain values from the WPILib swerve example. Not currently used: the robot's own values are
   * in {@link ChassisConstants}.
   */
  public static final class DriveConstants {
    private DriveConstants() {}


    // public static final int kFrontLeftDriveMotorPort = 0;
    // public static final int kRearLeftDriveMotorPort = 2;
    // public static final int kFrontRightDriveMotorPort = 4;
    // public static final int kRearRightDriveMotorPort = 6;

    // public static final int kFrontLeftTurningMotorPort = 1;
    // public static final int kRearLeftTurningMotorPort = 3;
    // public static final int kFrontRightTurningMotorPort = 5;
    // public static final int kRearRightTurningMotorPort = 7;

//    public static final int[] kFrontLeftTurningEncoderPorts = new int[] {0, 1};
//    public static final int[] kRearLeftTurningEncoderPorts = new int[] {2, 3};
//    public static final int[] kFrontRightTurningEncoderPorts = new int[] {4, 5};
//    public static final int[] kRearRightTurningEncoderPorts = new int[] {6, 7};

    /** Whether the front left turning encoder is reversed. Not currently used. */
    public static final boolean kFrontLeftTurningEncoderReversed = false;
    /** Whether the rear left turning encoder is reversed. Not currently used. */
    public static final boolean kRearLeftTurningEncoderReversed = true;
    /** Whether the front right turning encoder is reversed. Not currently used. */
    public static final boolean kFrontRightTurningEncoderReversed = false;
    /** Whether the rear right turning encoder is reversed. Not currently used. */
    public static final boolean kRearRightTurningEncoderReversed = true;

//    public static final int[] kFrontLeftDriveEncoderPorts = new int[] {8, 9};
//    public static final int[] kRearLeftDriveEncoderPorts = new int[] {10, 11};
//    public static final int[] kFrontRightDriveEncoderPorts = new int[] {12, 13};
//    public static final int[] kRearRightDriveEncoderPorts = new int[] {14, 15};

    /** Whether the front left drive encoder is reversed. Not currently used. */
    public static final boolean kFrontLeftDriveEncoderReversed = false;
    /** Whether the rear left drive encoder is reversed. Not currently used. */
    public static final boolean kRearLeftDriveEncoderReversed = true;
    /** Whether the front right drive encoder is reversed. Not currently used. */
    public static final boolean kFrontRightDriveEncoderReversed = false;
    /** Whether the rear right drive encoder is reversed. Not currently used. */
    public static final boolean kRearRightDriveEncoderReversed = true;

    // If you call DriveSubsystem.drive() with a different period make sure to update this.
    /** Robot loop period in seconds (the OpModeRobot default). Not currently used. */
    public static final double kDrivePeriod = OpModeRobot.DEFAULT_PERIOD;

    /** Example distance between the left and right wheels, in meters. */
    public static final double kTrackWidth = 0.5;
    /** Example distance between the front and rear wheels, in meters. */
    public static final double kWheelBase = 0.7;
    /** Swerve kinematics built from the example track width and wheel base. Not currently used. */
    public static final SwerveDriveKinematics kDriveKinematics =
        new SwerveDriveKinematics(
            new Translation2d(kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    /** Whether the gyro is reversed. Not currently used. */
    public static final boolean kGyroReversed = false;

    /**
     * Example static friction feedforward gain, in volts. Measure the real value with SysId. Not currently used.
     */
    public static final double ksVolts = 1;
    /**
     * Example velocity feedforward gain, in volt seconds per meter. Measure the real value with
     * SysId. Not currently used.
     */
    public static final double kvVoltSecondsPerMeter = 0.8;
    /**
     * Example acceleration feedforward gain, in volt seconds squared per meter. Measure the real
     * value with SysId. Not currently used.
     */
    public static final double kaVoltSecondsSquaredPerMeter = 0.15;

    /** Example maximum speed, in meters per second. Not currently used. */
    public static final double kMaxSpeedMetersPerSecond = 3;
  }

  /**
   * CAN bus and device IDs.
   */
  public static final class CANIdConstants {
    private CANIdConstants() {}

    /** SystemCore CAN bus that the PDH and SPARKs are wired to. */
    public static final CANPort kCanBus = CANPort.CAN_S0;

    /** CAN ID of the REV Power Distribution Hub. */
    public static final int kPDHCanID = 1;

    // Drive/Turn CAN IDs
    /** CAN ID of the rear right driving motor's SPARK Flex. */
    public static final int kRearRightDrivingCanId = 5;
    /** CAN ID of the rear left driving motor's SPARK Flex. */
    public static final int kRearLeftDrivingCanId = 10;
    /** CAN ID of the front left driving motor's SPARK Flex. */
    public static final int kFrontLeftDrivingCanId = 15;
    /** CAN ID of the front right driving motor's SPARK Flex. */
    public static final int kFrontRightDrivingCanId = 20;

    /** CAN ID of the rear right turning motor's SPARK MAX. */
    public static final int kRearRightTurningCanId = 6;
    /** CAN ID of the rear left turning motor's SPARK MAX. */
    public static final int kRearLeftTurningCanId = 11;
    /** CAN ID of the front left turning motor's SPARK MAX. */
    public static final int kFrontLeftTurningCanId = 16;
    /** CAN ID of the front right turning motor's SPARK MAX. */
    public static final int kFrontRightTurningCanId = 21;
  }
  
  /**
   * Dimensions, limits and module offsets for this robot's swerve chassis.
   */
  public static final class ChassisConstants {
    private ChassisConstants() {}

    /**
     * Maximum speed the drive code will command, in meters per second. This is a software limit,
     * not the robot's top speed: full stick deflection asks for this speed, and wheel speeds are
     * scaled down so no module exceeds it.
     */
    public static final double kMaxSpeedMetersPerSecond = Units.feetToMeters(100.0);      //(19.3 * 5.0);
    /** Maximum rotation rate the drive code will command at full stick, in radians per second. */
    public static final double kMaxAngularSpeed = 12 * Math.PI; // radians per second

    /** How fast the drive direction may change when rate limiting is on, in radians per second. */
    public static final double kDirectionSlewRate = 1.2; // radians per second
    /**
     * How fast the drive speed may change when rate limiting is on, as a fraction of full speed per
     * second (1 = 100% per second).
     */
    public static final double kMagnitudeSlewRate = 1.8; // percent per second (1 = 100%)
    /**
     * How fast the rotation rate may change when rate limiting is on, as a fraction of full
     * rotation speed per second (1 = 100% per second).
     */
    public static final double kRotationalSlewRate = 2.0; // percent per second (1 = 100%)

    /**
     * Drive gear ratio. Not currently used. The gearing in use is {@link ModuleConstants#kDrivingMotorReduction}.
     */
    public static final double kDriveGearRatio = 1.0;
    /** Steering gear ratio. Not currently used. */
    public static final double kSteerGearRatio = 1.0;


    /** Distance between the centers of the left and right wheels, in meters. */
    public static final double kTrackWidth = Units.inchesToMeters(25.75);
    /** Distance between the centers of the front and rear wheels, in meters. */
    public static final double kWheelBase = Units.inchesToMeters(23.00);
    /**
     * Distance from the robot center to a wheel, in meters, assuming a square chassis. Not currently used.
     */
    public static final double kWheelRadius = Math.sqrt(2.0 * Math.pow(kWheelBase, 2)) / 2.0;

    /**
     * Swerve kinematics for this robot. Module order is front left, front right, rear left, rear
     * right; this order is used for every module array in {@link first.robot.subsystems.Chassis}.
     */
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    /**
     * Angle of the front left module's absolute encoder zero relative to the chassis, in radians.
     */
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    /**
     * Angle of the front right module's absolute encoder zero relative to the chassis, in radians.
     */
    public static final double kFrontRightChassisAngularOffset = 0;
    /**
     * Angle of the rear left module's absolute encoder zero relative to the chassis, in radians.
     */
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    /**
     * Angle of the rear right module's absolute encoder zero relative to the chassis, in radians.
     */
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    /** Set to true to flip the sign of {@link first.robot.subsystems.Chassis#getTurnRate()}. */
    public static final boolean kGyroReversed = false;

    // Front Left
    /** Encoder position conversion factor for the front left module. Not currently used. */
    public static final double kFrontLeftEncoderPositionFactor = 1.0;
    /** Encoder velocity conversion factor for the front left module. Not currently used. */
    public static final double kFrontLeftEncoderVelocityFactor = kFrontLeftEncoderPositionFactor / 60.0;

    /** Whether the front left motor is inverted. Not currently used. */
    public static final boolean kFrontLeftMotorInverted = false;

    /** Proportional gain for the front left module. Not currently used. */
    public static final double kFrontLeftP = 0.0;
    /** Integral gain for the front left module. Not currently used. */
    public static final double kFrontLeftI = 0.0;
    /** Derivative gain for the front left module. Not currently used. */
    public static final double kFrontLeftD = 0.0;
    /** Feedforward gain for the front left module. Not currently used. */
    public static final double kFrontLeftFF = 0.0;
    /** Minimum controller output for the front left module. Not currently used. */
    public static final double kFrontLeftMinOutput = 0.0;
    /** Maximum controller output for the front left module. Not currently used. */
    public static final double kFrontLeftMaxOutput = 0.0;

    /** Idle mode for the front left motor. Not currently used. */
    public static final IdleMode kFrontLeftMotorIdleMode = IdleMode.kBrake;
    /** Current limit for the front left motor, in amps. Not currently used. */
    public static final int kFrontLeftMotorCurrentLimit = 0;

    // Front Right
    /** Encoder position conversion factor for the front right module. Not currently used. */
    public static final double kFrontRightEncoderPositionFactor = 1.0;
    /** Encoder velocity conversion factor for the front right module. Not currently used. */
    public static final double kFrontRightEncoderVelocityFactor = kFrontLeftEncoderPositionFactor / 60.0;

    /** Whether the front right motor is inverted. Not currently used. */
    public static final boolean kFrontrightMotorInverted = false;

    /** Proportional gain for the front right module. Not currently used. */
    public static final double kFrontRightP = 0.0;
    /** Integral gain for the front right module. Not currently used. */
    public static final double kFrontRightI = 0.0;
    /** Derivative gain for the front right module. Not currently used. */
    public static final double kFrontRightD = 0.0;
    /** Feedforward gain for the front right module. Not currently used. */
    public static final double kFrontRightFF = 0.0;
    /** Minimum controller output for the front right module. Not currently used. */
    public static final double kFrontRightMinOutput = 0.0;
    /** Maximum controller output for the front right module. Not currently used. */
    public static final double kFrontRightMaxOutput = 0.0;

    /** Idle mode for the front right motor. Not currently used. */
    public static final IdleMode kFrontRightMotorIdleMode = IdleMode.kBrake;
    /** Current limit for the front right motor, in amps. Not currently used. */
    public static final int kFrontRightMotorCurrentLimit = 0;

    /** Wheel circumference, in meters. */
    public static final double kWheelCirc = (Math.PI * ModuleConstants.kWheelDiameterMeters); // meters
    /**
     * Encoder counts per revolution. Not currently used. NEO and Vortex encoders report rotations.
     */
    public static final int kEncoderResolution = 1; // not used, NEO's native units are rotations
    /**
     * Gearbox ratio used to compute {@link #kPosFactor} and {@link #kVelFactor}. Not the MAXSwerve
     * ratio in use, which is {@link ModuleConstants#kDrivingMotorReduction}.
     */
    public static final double kGearBoxRatio = 6.12;
    /**
     * Meters of wheel travel per motor rotation, from {@link #kGearBoxRatio}. Not currently used.
     */
    public static final double kPosFactor = kWheelCirc / kGearBoxRatio; // Meters per Revolution
    /**
     * Meters per second of wheel speed per motor RPM, from {@link #kGearBoxRatio}. Not currently used.
     */
    public static final double kVelFactor = kWheelCirc / kGearBoxRatio / 60.0; // Meters per Second

  }

  /**
   * Free speeds of the motors used on the robot.
   */
  public static final class MotorConstants {
    private MotorConstants() {}

    /** Free speed of a NEO Vortex motor, in RPM. Used for the driving feedforward. */
    public static final double kVortexFreeSpeedRpm = 6784;
    /** Free speed of a NEO motor, in RPM. Not currently used. */
    public static final double kNeoFreeSpeedRpm = 5676;
    /** Free speed of a NEO 550 motor, in RPM. Not currently used. */
    public static final double k550FreeSpeedRpm = 11000;
    /**
     * Meant to be the wheel free speed, but holds the Vortex free speed in RPM. Not currently used.
     */
    public static final double kDriveWheelFreeSpeedRps = kVortexFreeSpeedRpm;
  }


  /**
   * Gearing and wheel size of the MAXSwerve modules.
   */
  public static final class ModuleConstants {
    private ModuleConstants() {}

    /** Maximum module steering speed, in radians per second. Not currently used. */
    public static final double kMaxModuleAngularSpeedRadiansPerSecond = 2 * Math.PI;
    /** Maximum module steering acceleration, in radians per second squared. Not currently used. */
    public static final double kMaxModuleAngularAccelerationRadiansPerSecondSquared = 2 * Math.PI;

    /** Gear reduction between the driving motor and the wheel (motor turns per wheel turn). */
    public static final double kDrivingMotorReduction = 6.751;
    /**
     * Encoder counts per revolution, for external encoders. Not currently used. Only used to compute other unused
     * constants.
     */
    public static final int kEncoderCPR = 1024;
    /** Wheel diameter, in meters. */
    public static final double kWheelDiameterMeters = 0.15;
    /** Meters of wheel travel per external encoder count. Not currently used. */
    public static final double kDriveEncoderDistancePerPulse =
        // Assumes the encoders are directly mounted on the wheel shafts
        (kWheelDiameterMeters * Math.PI) / kEncoderCPR;

    /** Radians of module angle per external encoder count. Not currently used. */
    public static final double kTurningEncoderDistancePerPulse =
        // Assumes the encoders are on a 1:1 reduction with the module shaft.
        (2 * Math.PI) / kEncoderCPR;

    /**
     * Proportional gain for a software module steering controller. Not currently used. Steering PID runs on
     * the SPARK; see {@link Configs.MAXSwerveModule}.
     */
    public static final double kPModuleTurningController = 1;

    /**
     * Proportional gain for a software module drive controller. Not currently used. Drive PID runs on the
     * SPARK; see {@link Configs.MAXSwerveModule}.
     */
    public static final double kPModuleDriveController = 1;
  }

  /**
   * Operator interface (driver controller) settings.
   */
  public static final class OIConstants {
    private OIConstants() {}

    /** Driver Station port of the driver's controller. */
    public static final int kDriverControllerPort = 0;
  }

  /**
   * Speed limits and controller gains for autonomous trajectory following.
   */
  public static final class AutoConstants {
    private AutoConstants() {}

    /** Maximum speed of autonomous trajectories, in meters per second. */
    public static final double kMaxSpeedMetersPerSecond = 3;
    /** Maximum acceleration of autonomous trajectories, in meters per second squared. */
    public static final double kMaxAccelerationMetersPerSecondSquared = 3;
    /** Maximum rotation rate of the autonomous heading controller, in radians per second. */
    public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI;
    /**
     * Maximum rotational acceleration of the autonomous heading controller, in radians per second
     * squared.
     */
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI;

    /** Proportional gain correcting x position error while following a trajectory. */
    public static final double kPXController = 1;
    /** Proportional gain correcting y position error while following a trajectory. */
    public static final double kPYController = 1;
    /** Proportional gain correcting heading error while following a trajectory. */
    public static final double kPThetaController = 1;

    /** Speed and acceleration limits for the profiled heading controller. */
    public static final TrapezoidProfile.Constraints kThetaControllerConstraints =
        new TrapezoidProfile.Constraints(
            kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
  }
}
