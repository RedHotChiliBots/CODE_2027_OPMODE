package first.robot;

import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import first.robot.Constants.ModuleConstants;
import first.robot.Constants.MotorConstants;

/** SPARK motor controller configurations, applied once when each motor is created. */
public final class Configs {
	private Configs() {}

	/**
	 * Configurations and unit conversions for a MAXSwerve module. Used by {@link
	 * first.robot.subsystems.MAXSwerveModule}.
	 */
	public static final class MAXSwerveModule {
		private MAXSwerveModule() {}

		/**
		 * Driving motor (SPARK Flex): brake mode, 50 A current limit, and velocity PID with feedforward
		 * on the motor's built-in encoder. Setpoints are in motor RPM.
		 */
		public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();
		/**
		 * Turning motor (SPARK MAX): brake mode, inverted, 20 A current limit, and position PID on the
		 * absolute encoder, wrapping at one rotation. Setpoints are in absolute-encoder rotations.
		 */
		public static final SparkMaxConfig turningConfig = new SparkMaxConfig();

		// REVLib 2027 removed encoder conversion factors: the SPARK now always reports
		// motor rotations / RPM (driving) and absolute-encoder rotations / RPM (turning).
		// These factors convert those native units to meters and radians in Java.

		/** Meters of wheel travel per driving-motor rotation. */
		public static final double kDrivingPositionFactor = ModuleConstants.kWheelDiameterMeters * Math.PI
				/ ModuleConstants.kDrivingMotorReduction;
		/** Meters per second of wheel speed per driving-motor RPM. */
		public static final double kDrivingVelocityFactor = kDrivingPositionFactor / 60.0;
		/** Radians of module angle per absolute-encoder rotation. */
		public static final double kTurningPositionFactor = 2 * Math.PI;
		/** Radians per second of module angle per absolute-encoder RPM. */
		public static final double kTurningVelocityFactor = kTurningPositionFactor / 60.0;

		static {
			// Feedforward is now in volts per native velocity unit (volts per motor RPM):
			// full battery voltage at the motor's free speed.
			double drivingVelocityFeedForward = 12.0 / MotorConstants.kVortexFreeSpeedRpm;

			drivingConfig
					.idleMode(IdleMode.kBrake)
					.smartCurrentLimit(50);
			drivingConfig.closedLoop
					.feedbackSensor(FeedbackSensor.kPrimaryEncoder)
					// These are example gains you may need to them for your own robot!
					// The old gain was 0.045 per (m/s) of error; the error is now in motor RPM.
					.pid(0.045 * kDrivingVelocityFactor, 0, 0)
					.outputRange(-1, 1);
			drivingConfig.closedLoop.feedForward
					.kV(drivingVelocityFeedForward);
			// drivingConfig.signals
			// 		.appliedOutputPeriodMs(10);
					// .primaryEncoderVelocityPeriodMs(20)
					// .primaryEncoderPositionPeriodMs(20)
					// .analogVoltagePeriodMs(20)
					// .externalOrAltEncoderPosition(20)
					// .externalOrAltEncoderVelocity(20)
					// .absoluteEncoderPositionPeriodMs(20)
					// .absoluteEncoderVelocityPeriodMs(20);

			turningConfig
					.idleMode(IdleMode.kBrake)
					.inverted(true)
					.smartCurrentLimit(20);
			turningConfig.absoluteEncoder
					// Invert the turning encoder, since the output shaft rotates in the opposite
					// direction of the steering motor in the MAXSwerve Module.
					.inverted(false);	// SDS was true
			turningConfig.closedLoop
					.feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
					// These are example gains you may need to them for your own robot!
					// The old gain was 1 per radian of error; the error is now in rotations.
					.pid(1 * kTurningPositionFactor, 0, 0)
					.outputRange(-1, 1)
					// Enable PID wrap around for the turning motor. This will allow the PID
					// controller to go through 0 to get to the setpoint i.e. going from 350 degrees
					// to 10 degrees will go through 0 rather than the other direction which is a
					// longer route. The range is one absolute-encoder rotation.
					.positionWrappingEnabled(true)
					.positionWrappingInputRange(0.0, 1.0);
			// turningConfig.signals
			// 		.appliedOutputPeriodMs(10);
					// .primaryEncoderVelocityPeriodMs(20)
					// .primaryEncoderPositionPeriodMs(20)
					// .analogVoltagePeriodMs(20)
					// .externalOrAltEncoderPosition(20)
					// .externalOrAltEncoderVelocity(20)
					// .absoluteEncoderPositionPeriodMs(20)
					// .absoluteEncoderVelocityPeriodMs(20);
		}
	}
}
