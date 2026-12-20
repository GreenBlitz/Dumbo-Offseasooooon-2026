package frc.robot.subsystems.constants.pivot;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.IDs;
import frc.robot.RobotConstants;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmSimulationConstants;
import frc.robot.subsystems.arm.TalonFXArmBuilder;
import frc.utils.angle2d.Angle2d;

public class PivotConstants {

	public static String LOG_PATH = RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Pivot";
	public static Phoenix6DeviceID ID = IDs.TalonFXIDs.PIVOT;

	public static FeedbackConfigs FEEDBACK_CONFIG = new FeedbackConfigs();
	public static final Slot0Configs REAL_SLOT = new Slot0Configs();
	public static final Slot0Configs SIMULATION_SLOT = new Slot0Configs();

	static {
		FEEDBACK_CONFIG.RotorToSensorRatio = 1;
		FEEDBACK_CONFIG.SensorToMechanismRatio = 1;

		REAL_SLOT.kP = 600;
		REAL_SLOT.kI = 0;
		REAL_SLOT.kD = 0;
		REAL_SLOT.kS = 0.3;
		REAL_SLOT.kG = 0;
		REAL_SLOT.kV = 0;
		REAL_SLOT.kA = 0;
		REAL_SLOT.GravityType = GravityTypeValue.Arm_Cosine;
		REAL_SLOT.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;

		SIMULATION_SLOT.kP = 150;
		SIMULATION_SLOT.kI = 0;
		SIMULATION_SLOT.kD = 0;
		SIMULATION_SLOT.kG = 0;
		SIMULATION_SLOT.kS = 0;
		SIMULATION_SLOT.GravityType = GravityTypeValue.Arm_Cosine;
	}

	public static SysIdRoutine.Config SYS_ID_CONFIG_ROUTINE = new SysIdRoutine.Config(
		Units.Volt.of(1).per(Units.Second),
		Units.Volt.of(7),
		null,
		state -> SignalLogger.writeString(LOG_PATH + "/state", state.toString())
	);

	public static double ARBITRARY_FEEDFORWARD = 0;
	public static double CURRENT_LIMIT = 40;
	public static double SIGNAL_FREQUENCY = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
	public static final double MOMENT_OF_INERTIA = 0.001;

	public static boolean IS_INVERTED = false;

	public static final Angle2d MAXIMUM_POSITION = Angle2d.fromDegrees(55);
	public static final Angle2d MINIMUM_POSITION = Angle2d.fromDegrees(27.5);

	public static final Angle2d FORWARD_SOFTWARE_LIMIT = Angle2d.fromDegrees(50);
	public static final Angle2d REVERSE_SOFTWARE_LIMIT = Angle2d.fromDegrees(30);

	public static final double PIVOT_LENGTH_METERS = 0.2;

	public static ArmSimulationConstants SIMULATION_CONSTANTS = new ArmSimulationConstants(
		MAXIMUM_POSITION,
		MINIMUM_POSITION,
		MINIMUM_POSITION,
		MOMENT_OF_INERTIA,
		PIVOT_LENGTH_METERS
	);

	public static Arm createPivot() {
		return new TalonFXArmBuilder().withSupplyCurrentLimit(CURRENT_LIMIT)
			.withStatorCurrentLimit(CURRENT_LIMIT)
			.withInverted(IS_INVERTED)
			.withSysIdRoutineConfig(SYS_ID_CONFIG_ROUTINE)
			.withFeedbackConfigs(FEEDBACK_CONFIG)
			.withSlotsConfig(REAL_SLOT, SIMULATION_SLOT)
			.withSignalsFrequency(SIGNAL_FREQUENCY)
			.withArbitraryFeedForward(ARBITRARY_FEEDFORWARD)
			.withForwardSoftwareLimit(FORWARD_SOFTWARE_LIMIT)
			.withReverseSoftwareLimit(REVERSE_SOFTWARE_LIMIT)
			.withSimulationConstants(SIMULATION_CONSTANTS)
			.buildArm(LOG_PATH, ID);
	}

}
