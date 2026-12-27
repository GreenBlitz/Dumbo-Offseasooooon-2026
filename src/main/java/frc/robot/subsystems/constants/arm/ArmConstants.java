package frc.robot.subsystems.constants.arm;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import frc.robot.IDs;
import frc.robot.RobotConstants;
import frc.robot.hardware.phoenix6.angleencoder.CANCoderEncoder;
import frc.robot.subsystems.arm.ArmSimulationConstants;
import frc.robot.subsystems.arm.DynamicMotionMagicArm;
import frc.robot.subsystems.arm.TalonFXArmBuilder;
import frc.utils.InterpolationMap;
import frc.utils.angle2d.Angle2d;

import java.util.Map;

public class ArmConstants {

	public static String LOG_PATH = RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Arm";

	public static String CANCODER_LOG_PATH = LOG_PATH + "/CANCoder";

	public static FeedbackConfigs FEEDBACK_CONFIG = new FeedbackConfigs();
	public static final Slot0Configs REAL_SLOT = new Slot0Configs();
	public static final Slot0Configs SIMULATION_SLOT = new Slot0Configs();

	static {
		FEEDBACK_CONFIG.RotorToSensorRatio = 1;
		FEEDBACK_CONFIG.SensorToMechanismRatio = 1;

		REAL_SLOT.kP = 0;
		REAL_SLOT.kI = 0;
		REAL_SLOT.kD = 0;
		REAL_SLOT.kS = 0;
		REAL_SLOT.kG = 0;
		REAL_SLOT.kA = 0;
		REAL_SLOT.kV = 0;
		REAL_SLOT.GravityType = GravityTypeValue.Arm_Cosine;
		REAL_SLOT.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;

		SIMULATION_SLOT.kP = 1;
		SIMULATION_SLOT.kI = 0;
		SIMULATION_SLOT.kD = 0;
		SIMULATION_SLOT.kG = 0;
		SIMULATION_SLOT.kS = 0;
		SIMULATION_SLOT.GravityType = GravityTypeValue.Arm_Cosine;
	}

	public static double ARBITRARY_FEEDFORWARD = 0;
	public static double CURRENT_LIMIT = 40;
	public static double SIGNAL_FREQUENCY = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
	public static final double MOMENT_OF_INERTIA = 0.001;

	public static boolean IS_INVERTED = false;

	public static final Angle2d MAXIMUM_POSITION = Angle2d.fromDegrees(55);
	public static final Angle2d MINIMUM_POSITION = Angle2d.fromDegrees(27.5);

	public static final Angle2d FORWARD_SOFTWARE_LIMIT = Angle2d.fromDegrees(50);
	public static final Angle2d REVERSE_SOFTWARE_LIMIT = Angle2d.fromDegrees(30);

	public static final double ARM_LENGTH_METERS = 0.6;

	public static final Angle2d MAX_VELOCITY_ANGLES_PER_SECOND = Angle2d.fromDegrees(50);
	public static final Angle2d MAX_ACCELERATION_ANGLES_PER_SECOND_SQUARED = Angle2d.fromDegrees(10);

	public static final Angle2d CRUISE_VELOCITY_ANGLES_PER_SECOND = Angle2d.fromRotations(3);
	public static final Angle2d ACCELERATION_ANGLES_PER_SECOND_SQUARED = Angle2d.fromRotations(3);

	public static final InterpolationMap<Double, Angle2d> CORAL_SCORE_DISTANCE_ANGLE_MAP = new InterpolationMap<>(
		InverseInterpolator.forDouble(),
		InterpolationMap.interpolatorForAngle2d(),
		Map.of(
			0.0,
			Angle2d.fromDegrees(0),
			0.48,
			Angle2d.fromDegrees(0),
			0.59,
			Angle2d.fromDegrees(7.5),
			0.65,
			Angle2d.fromDegrees(10),
			0.70,
			Angle2d.fromDegrees(18.5)
		)
	);

	public static ArmSimulationConstants SIMULATION_CONSTANTS = new ArmSimulationConstants(
		MAXIMUM_POSITION,
		MINIMUM_POSITION,
		MINIMUM_POSITION,
		MOMENT_OF_INERTIA,
		ARM_LENGTH_METERS
	);

	public static DynamicMotionMagicArm createArm(CANCoderEncoder armCanCoder) {
		return new TalonFXArmBuilder().withSupplyCurrentLimit(CURRENT_LIMIT)
			.withStatorCurrentLimit(CURRENT_LIMIT)
			.withInverted(IS_INVERTED)
			.withFeedbackConfigs(FEEDBACK_CONFIG.withFusedCANcoder(armCanCoder.getDevice()))
			.withSlotsConfig(REAL_SLOT, SIMULATION_SLOT)
			.withSignalsFrequency(SIGNAL_FREQUENCY)
			.withArbitraryFeedForward(ARBITRARY_FEEDFORWARD)
			.withForwardSoftwareLimit(FORWARD_SOFTWARE_LIMIT)
			.withReverseSoftwareLimit(REVERSE_SOFTWARE_LIMIT)
			.withSimulationConstants(SIMULATION_CONSTANTS)
			.buildDynamicMotionMagicArm(
				LOG_PATH,
				IDs.TalonFXIDs.ARM,
				MAX_VELOCITY_ANGLES_PER_SECOND,
				MAX_ACCELERATION_ANGLES_PER_SECOND_SQUARED
			);
	}

	public static CANCoderEncoder createArmCanCoder() {
		return new CANCoderEncoder(
			CANCODER_LOG_PATH,
			new CANcoder(IDs.CANCoderIDs.ARM.id(), IDs.CANCoderIDs.ARM.busChain().getCANBus()),
			SIGNAL_FREQUENCY,
			IDs.CANCoderIDs.ARM.busChain()
		);
	}

}
