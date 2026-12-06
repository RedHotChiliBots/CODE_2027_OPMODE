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
  public static final class DriveConstants {  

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

    public static final boolean kFrontLeftTurningEncoderReversed = false;
    public static final boolean kRearLeftTurningEncoderReversed = true;
    public static final boolean kFrontRightTurningEncoderReversed = false;
    public static final boolean kRearRightTurningEncoderReversed = true;

//    public static final int[] kFrontLeftDriveEncoderPorts = new int[] {8, 9};
//    public static final int[] kRearLeftDriveEncoderPorts = new int[] {10, 11};
//    public static final int[] kFrontRightDriveEncoderPorts = new int[] {12, 13};
//    public static final int[] kRearRightDriveEncoderPorts = new int[] {14, 15};

    public static final boolean kFrontLeftDriveEncoderReversed = false;
    public static final boolean kRearLeftDriveEncoderReversed = true;
    public static final boolean kFrontRightDriveEncoderReversed = false;
    public static final boolean kRearRightDriveEncoderReversed = true;

    // If you call DriveSubsystem.drive() with a different period make sure to update this.
    public static final double kDrivePeriod = OpModeRobot.DEFAULT_PERIOD;

    public static final double kTrackWidth = 0.5;
    // Distance between centers of right and left wheels on robot
    public static final double kWheelBase = 0.7;
    // Distance between front and back wheels on robot
    public static final SwerveDriveKinematics kDriveKinematics =
        new SwerveDriveKinematics(
            new Translation2d(kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    public static final boolean kGyroReversed = false;

    // These are example values only - DO NOT USE THESE FOR YOUR OWN ROBOT!
    // These characterization values MUST be determined either experimentally or theoretically
    // for *your* robot's drive.
    // The SysId tool provides a convenient method for obtaining these values for your robot.
    public static final double ksVolts = 1;
    public static final double kvVoltSecondsPerMeter = 0.8;
    public static final double kaVoltSecondsSquaredPerMeter = 0.15;

    public static final double kMaxSpeedMetersPerSecond = 3;
  }

  public static final class CANIdConstants {
    // SystemCore CAN bus that the PDH and SPARKs are wired to.
    public static final CANPort kCanBus = CANPort.CAN_S0;

    public static final int kPDHCanID = 1;

    // Drive/Turn CAN IDs
    public static final int kRearRightDrivingCanId = 5;
    public static final int kRearLeftDrivingCanId = 10;
    public static final int kFrontLeftDrivingCanId = 15;
    public static final int kFrontRightDrivingCanId = 20;

    public static final int kRearRightTurningCanId = 6;
    public static final int kRearLeftTurningCanId = 11;
    public static final int kFrontLeftTurningCanId = 16;
    public static final int kFrontRightTurningCanId = 21;
  }
  
  public static final class ChassisConstants {
    // Driving Parameters - Note that these are not the maximum capable speeds of
    // the robot, rather the allowed maximum speeds
    public static final double kMaxSpeedMetersPerSecond = Units.feetToMeters(7.0);      //(19.3 * 5.0);
    public static final double kMaxAngularSpeed = Math.PI;      //12 * Math.PI; // radians per second

    public static final double kDirectionSlewRate = 1.2; // radians per second
    public static final double kMagnitudeSlewRate = 1.8; // percent per second (1 = 100%)
    public static final double kRotationalSlewRate = 2.0; // percent per second (1 = 100%)

    public static final double kDriveGearRatio = 1.0;
    public static final double kSteerGearRatio = 1.0;


    public static final double kTrackWidth = Units.inchesToMeters(25.75);
    // Distance between centers of right and left wheels on robot
    public static final double kWheelBase = Units.inchesToMeters(23.00);
    // Distance between front and back wheels on robot
    public static final double kWheelRadius = Math.sqrt(2.0 * Math.pow(kWheelBase, 2)) / 2.0;

    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // Angular offsets of the modules relative to the chassis in radians
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    public static final boolean kGyroReversed = false;

    // Front Left
    public static final double kFrontLeftEncoderPositionFactor = 1.0;
    public static final double kFrontLeftEncoderVelocityFactor = kFrontLeftEncoderPositionFactor / 60.0;

    public static final boolean kFrontLeftMotorInverted = false;

    public static final double kFrontLeftP = 0.0;
    public static final double kFrontLeftI = 0.0;
    public static final double kFrontLeftD = 0.0;
    public static final double kFrontLeftFF = 0.0;
    public static final double kFrontLeftMinOutput = 0.0;
    public static final double kFrontLeftMaxOutput = 0.0;

    public static final IdleMode kFrontLeftMotorIdleMode = IdleMode.kBrake;
    public static final int kFrontLeftMotorCurrentLimit = 0;

    // Front Right
    public static final double kFrontRightEncoderPositionFactor = 1.0;
    public static final double kFrontRightEncoderVelocityFactor = kFrontLeftEncoderPositionFactor / 60.0;

    public static final boolean kFrontrightMotorInverted = false;

    public static final double kFrontRightP = 0.0;
    public static final double kFrontRightI = 0.0;
    public static final double kFrontRightD = 0.0;
    public static final double kFrontRightFF = 0.0;
    public static final double kFrontRightMinOutput = 0.0;
    public static final double kFrontRightMaxOutput = 0.0;

    public static final IdleMode kFrontRightMotorIdleMode = IdleMode.kBrake;
    public static final int kFrontRightMotorCurrentLimit = 0;

    public static final double kWheelCirc = (Math.PI * ModuleConstants.kWheelDiameterMeters); // meters
    public static final int kEncoderResolution = 1; // not used, NEO's native units are rotations
    public static final double kGearBoxRatio = 6.12;
    public static final double kPosFactor = kWheelCirc / kGearBoxRatio; // Meters per Revolution
    public static final double kVelFactor = kWheelCirc / kGearBoxRatio / 60.0; // Meters per Second

  }

  public static final class MotorConstants {
    public static final double kVortexFreeSpeedRpm = 6784;
    public static final double kNeoFreeSpeedRpm = 5676;
    public static final double k550FreeSpeedRpm = 11000;
    public static final double kDriveWheelFreeSpeedRps = kVortexFreeSpeedRpm;
  }


  public static final class ModuleConstants {
    public static final double kMaxModuleAngularSpeedRadiansPerSecond = 2 * Math.PI;
    public static final double kMaxModuleAngularAccelerationRadiansPerSecondSquared = 2 * Math.PI;

    public static final double kDrivingMotorReduction = 6.751;
    public static final int kEncoderCPR = 1024;
    public static final double kWheelDiameterMeters = 0.15;
    public static final double kDriveEncoderDistancePerPulse =
        // Assumes the encoders are directly mounted on the wheel shafts
        (kWheelDiameterMeters * Math.PI) / kEncoderCPR;

    public static final double kTurningEncoderDistancePerPulse =
        // Assumes the encoders are on a 1:1 reduction with the module shaft.
        (2 * Math.PI) / kEncoderCPR;

    public static final double kPModuleTurningController = 1;

    public static final double kPModuleDriveController = 1;
  }

  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static final class AutoConstants {
    public static final double kMaxSpeedMetersPerSecond = 3;
    public static final double kMaxAccelerationMetersPerSecondSquared = 3;
    public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI;
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI;

    public static final double kPXController = 1;
    public static final double kPYController = 1;
    public static final double kPThetaController = 1;

    // Constraint for the motion profiled robot angle controller
    public static final TrapezoidProfile.Constraints kThetaControllerConstraints =
        new TrapezoidProfile.Constraints(
            kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
  }
}
