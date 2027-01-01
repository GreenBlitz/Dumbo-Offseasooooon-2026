package frc.robot.subsystems.constants.arm;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.IDs;
import frc.robot.RobotConstants;
import frc.robot.hardware.phoenix6.angleencoder.CANCoderEncoder;
import frc.robot.subsystems.arm.ArmSimulationConstants;
import frc.robot.subsystems.arm.DynamicMotionMagicArm;
import frc.robot.subsystems.arm.TalonFXArmBuilder;
import frc.utils.angle2d.Angle2d;

import static edu.wpi.first.units.Units.*;

public class ArmConstants {

	public static String LOG_PATH = RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Arm";

	public static String CANCODER_LOG_PATH = LOG_PATH + "/CANCoder";

	public static FeedbackConfigs FEEDBACK_CONFIG = new FeedbackConfigs();
	public static final Slot0Configs REAL_SLOT = new Slot0Configs();
	public static final Slot0Configs SIMULATION_SLOT = new Slot0Configs();
	public static final CANcoderConfiguration CANCODER_CONFIGURATION = new CANcoderConfiguration();

	private static final Velocity<VoltageUnit> CONFIG_RAMP_RATE = Volts.of(0.5).per(Second);
	private static final Voltage CONFIG_STEP_VOLTAGE = Volts.of(3);
	private static final Time CONFIG_TIMEOUT = Seconds.of(100);

	public static SysIdRoutine.Config SYS_ID_CONFIG_ROUTINE;

	static {
		FEEDBACK_CONFIG.RotorToSensorRatio = 450.0 / 7.0;
		FEEDBACK_CONFIG.SensorToMechanismRatio = 1;
		FEEDBACK_CONFIG.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
		FEEDBACK_CONFIG.FeedbackRemoteSensorID = IDs.CANCoderIDs.ARM.id();

		REAL_SLOT.kP = 70;
		REAL_SLOT.kI = 0;
		REAL_SLOT.kD = 25;
		REAL_SLOT.kS = 0;
		REAL_SLOT.kG = 0.25	;
		REAL_SLOT.kA = 0.59809;
		REAL_SLOT.kV = 7.8023;
		REAL_SLOT.GravityType = GravityTypeValue.Arm_Cosine;
		REAL_SLOT.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;

		SIMULATION_SLOT.kP = 0;
		SIMULATION_SLOT.kI = 0;
		SIMULATION_SLOT.kD = 0;
		SIMULATION_SLOT.kG = 0;
		SIMULATION_SLOT.kS = 0;
		SIMULATION_SLOT.GravityType = GravityTypeValue.Arm_Cosine;

		SYS_ID_CONFIG_ROUTINE = new SysIdRoutine.Config(
				CONFIG_RAMP_RATE,
				CONFIG_STEP_VOLTAGE,
				CONFIG_TIMEOUT,
				state -> SignalLogger.writeString("Arm/state", state.toString())
		);
	}

	public static double ARBITRARY_FEEDFORWARD = 0.2;
	public static double CURRENT_LIMIT = 40;
	public static double SIGNAL_FREQUENCY = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
	public static final double MOMENT_OF_INERTIA = 0.001;

	public static boolean IS_INVERTED = false;

	public static final Angle2d MAXIMUM_POSITION = Angle2d.fromDegrees(184.21875);
	public static final Angle2d ELEVATOR_CLOSED_MINIMUM_POSITION = Angle2d.fromDegrees(-18.105469);

	public static final Angle2d FORWARD_SOFTWARE_LIMIT = Angle2d.fromDegrees(180);
	public static final Angle2d ELEVATOR_CLOSED_REVERSED_SOFTWARE_LIMIT = Angle2d.fromDegrees(-15);

	public static final double ARM_LENGTH_METERS = 0.6;

	public static final Angle2d MAX_VELOCITY_ANGLES_PER_SECOND = Angle2d.fromDegrees(50);
	public static final Angle2d MAX_ACCELERATION_ANGLES_PER_SECOND_SQUARED = Angle2d.fromDegrees(10);

	public static DynamicMotionMagicArm createArm(CANCoderEncoder armCanCoder) {
		return new TalonFXArmBuilder().withSupplyCurrentLimit(CURRENT_LIMIT)
			.withStatorCurrentLimit(CURRENT_LIMIT)
			.withInverted(IS_INVERTED)
			.withFeedbackConfigs(FEEDBACK_CONFIG)
			.withSlotsConfig(REAL_SLOT, SIMULATION_SLOT)
			.withSignalsFrequency(SIGNAL_FREQUENCY)
			.withSysIdRoutineConfig(SYS_ID_CONFIG_ROUTINE)
			.withArbitraryFeedForward(ARBITRARY_FEEDFORWARD)
			.withForwardSoftwareLimit(FORWARD_SOFTWARE_LIMIT)
			.withReverseSoftwareLimit(ELEVATOR_CLOSED_REVERSED_SOFTWARE_LIMIT)
			.withSimulationConstants(new ArmSimulationConstants(
					MAXIMUM_POSITION,
					ELEVATOR_CLOSED_REVERSED_SOFTWARE_LIMIT,
					armCanCoder.getPosition(),
					MOMENT_OF_INERTIA,
					ARM_LENGTH_METERS
			))
			.buildDynamicMotionMagicArm(
				LOG_PATH,
				IDs.TalonFXIDs.ARM,
				MAX_VELOCITY_ANGLES_PER_SECOND,
				MAX_ACCELERATION_ANGLES_PER_SECOND_SQUARED
			);
	}

	public static CANCoderEncoder createArmCanCoder() {
		CANCoderEncoder encoder =  new CANCoderEncoder(
			CANCODER_LOG_PATH,
			new CANcoder(IDs.CANCoderIDs.ARM.id(), IDs.CANCoderIDs.ARM.busChain().getCANBus()),
			SIGNAL_FREQUENCY,
			IDs.CANCoderIDs.ARM.busChain()
		);

		CANCODER_CONFIGURATION.MagnetSensor.MagnetOffset = -0.295654296875;
		CANCODER_CONFIGURATION.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 0.638916015625;
		CANCODER_CONFIGURATION.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;

		encoder.applyConfig(CANCODER_CONFIGURATION, 5);
		return encoder;
	}

}
