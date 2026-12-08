// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems;

import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.RelativeEncoder;

import first.robot.Configs;
import first.robot.Constants.CANIdConstants;

/**
 * One REV MAXSwerve module: a SPARK Flex driving motor and a SPARK MAX turning motor with a
 * Through Bore absolute encoder. Converts between the SPARKs' native units and meters/radians, and
 * models the module when running in simulation.
 */
public class MAXSwerveModule {
	private final SparkFlex m_drivingSpark;
	private final SparkMax m_turningSpark;

	private final RelativeEncoder m_drivingEncoder;
	private final AbsoluteEncoder m_turningEncoder;

	private final SparkClosedLoopController m_drivingClosedLoopController;
	private final SparkClosedLoopController m_turningClosedLoopController;

	private int m_drivingCANId = 0;
	private int m_turningCANId = 0;

	private double m_chassisAngularOffset = 0;
	private SwerveModuleVelocity m_desiredState = new SwerveModuleVelocity(0.0, new Rotation2d());

	// Simulation: the SPARKs don't move in simulation, so the module is assumed to
	// reach its commanded speed and angle instantly. Distance is integrated here.
	private double m_simDrivePos = 0.0;

	/**
	 * Constructs a MAXSwerveModule and configures the driving and turning motor,
	 * encoder, and PID controller. This configuration is specific to the REV
	 * MAXSwerve Module built with NEOs, SPARKS MAX, and a Through Bore
	 * Encoder.
	 *
	 * @param drivingCANId CAN ID of the driving motor's SPARK Flex
	 * @param turningCANId CAN ID of the turning motor's SPARK MAX
	 * @param chassisAngularOffset angle of the module's absolute encoder zero relative to the
	 *     chassis, in radians
	 */
	public MAXSwerveModule(int drivingCANId, int turningCANId, double chassisAngularOffset) {
		m_drivingCANId = drivingCANId;
		m_turningCANId = turningCANId;

		m_drivingSpark = new SparkFlex(CANIdConstants.kCanBus, drivingCANId, MotorType.kBrushless);
		m_turningSpark = new SparkMax(CANIdConstants.kCanBus, turningCANId, MotorType.kBrushless);

		m_drivingEncoder = m_drivingSpark.getEncoder();
		m_turningEncoder = m_turningSpark.getAbsoluteEncoder();

		m_drivingClosedLoopController = m_drivingSpark.getClosedLoopController();
		m_turningClosedLoopController = m_turningSpark.getClosedLoopController();

		// Apply the respective configurations to the SPARKS. Reset parameters before
		// applying the configuration to bring the SPARK to a known good state. Persist
		// the settings to the SPARK to avoid losing them on a power cycle.
		m_drivingSpark.configure(Configs.MAXSwerveModule.drivingConfig, ResetMode.kResetSafeParameters,
				PersistMode.kPersistParameters);
		m_turningSpark.configure(Configs.MAXSwerveModule.turningConfig, ResetMode.kResetSafeParameters,
				PersistMode.kPersistParameters);

		m_chassisAngularOffset = chassisAngularOffset;
		m_desiredState.angle = new Rotation2d(getTurnPos());
		m_drivingEncoder.setPosition(0);
	}

	/**
	 * Returns the current state of the module.
	 *
	 * @return The current state of the module.
	 */
	public SwerveModuleVelocity getState() {
		if (RobotBase.isSimulation()) {
			return new SwerveModuleVelocity(m_desiredState.velocity, m_desiredState.angle);
		}
		// Apply chassis angular offset to the encoder position to get the position
		// relative to the chassis.
		return new SwerveModuleVelocity(getDriveVel(),
				new Rotation2d(getTurnPos() - m_chassisAngularOffset));
	}

	/**
	 * Returns the current position of the module.
	 *
	 * @return The current position of the module.
	 */
	public SwerveModulePosition getPosition() {
		if (RobotBase.isSimulation()) {
			return new SwerveModulePosition(m_simDrivePos, m_desiredState.angle);
		}
		// Apply chassis angular offset to the encoder position to get the position
		// relative to the chassis.
		return new SwerveModulePosition(
				getDrivePos(),
				new Rotation2d(getTurnPos() - m_chassisAngularOffset));
	}

	/**
	 * Sets the desired state for the module.
	 *
	 * @param desiredState Desired state with speed and angle.
	 */
	public void setDesiredState(SwerveModuleVelocity desiredState) {
		// Apply chassis angular offset to the desired state.
		SwerveModuleVelocity correctedDesiredState = new SwerveModuleVelocity(
				desiredState.velocity,
				desiredState.angle.plus(Rotation2d.fromRadians(m_chassisAngularOffset)));

		// Optimize the reference state to avoid spinning further than 90 degrees.
		// optimize() returns a new object in 2027; it no longer changes this one.
		correctedDesiredState = correctedDesiredState.optimize(new Rotation2d(getTurnPos()));

		// Command driving and turning SPARKS towards their respective setpoints.
		// The SPARKs work in native units: motor RPM for driving and absolute-encoder
		// rotations for turning. The wrapping range of [0, 1) handles negative angles.
		m_drivingClosedLoopController.setSetpoint(
				correctedDesiredState.velocity / Configs.MAXSwerveModule.kDrivingVelocityFactor,
				ControlType.kVelocity);
		m_turningClosedLoopController.setSetpoint(
				correctedDesiredState.angle.getRadians() / Configs.MAXSwerveModule.kTurningPositionFactor,
				ControlType.kPosition);

		m_desiredState = desiredState;
	}

	/**
	 * Gets the wheel speed from the driving motor's encoder.
	 *
	 * @return wheel speed in meters per second
	 */
	public double getDriveVel() {
		return m_drivingEncoder.getVelocity().get() * Configs.MAXSwerveModule.kDrivingVelocityFactor;
	}

	/**
	 * Gets the distance the wheel has travelled since the encoder was last reset.
	 *
	 * @return distance in meters
	 */
	public double getDrivePos() {
		return m_drivingEncoder.getPosition().get() * Configs.MAXSwerveModule.kDrivingPositionFactor;
	}

	/**
	 * Gets the module angle from the absolute encoder, without the chassis angular offset.
	 *
	 * @return angle in radians
	 */
	public double getTurnPos() {
		return m_turningEncoder.getPosition().get() * Configs.MAXSwerveModule.kTurningPositionFactor;
	}

	/**
	 * Gets the CAN ID of the driving motor's SPARK Flex.
	 *
	 * @return driving CAN ID
	 */
	public int getDrivingCANId() {
		return m_drivingCANId;
	}

	/**
	 * Gets the CAN ID of the turning motor's SPARK MAX.
	 *
	 * @return turning CAN ID
	 */
	public int getTurningCANId() {
		return m_turningCANId;
	}

	/** Zeroes all the SwerveModule encoders. */
	public void resetEncoders() {
		m_drivingEncoder.setPosition(0);
		m_simDrivePos = 0.0;
	}

	/**
	 * Advances the simulated module by one time step, driving at the commanded speed.
	 *
	 * @param dtSeconds time since the last update
	 */
	public void simulationUpdate(double dtSeconds) {
		m_simDrivePos += m_desiredState.velocity * dtSeconds;
	}
}