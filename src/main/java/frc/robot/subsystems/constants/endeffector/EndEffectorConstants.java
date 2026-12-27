package frc.robot.subsystems.constants.endeffector;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.IDs;
import frc.robot.RobotConstants;
import frc.robot.hardware.digitalinput.IDigitalInput;
import frc.robot.hardware.digitalinput.channeled.ChanneledDigitalInput;
import frc.robot.subsystems.roller.Roller;
import frc.robot.subsystems.roller.RollerSimulationConstants;
import frc.robot.subsystems.roller.TalonFXRollerBuilder;

public class EndEffectorConstants {

	public static String LOG_PATH = RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/EndEffector";

	public static FeedbackConfigs FEEDBACK_CONFIG = new FeedbackConfigs();

	static {
		FEEDBACK_CONFIG.RotorToSensorRatio = 1;
		FEEDBACK_CONFIG.SensorToMechanismRatio = 1;
	}

	public static SysIdRoutine.Config SYS_ID_CONFIG_ROUTINE = new SysIdRoutine.Config();

	public static double ARBITRARY_FEEDFORWARD = 0;
	public static double CURRENT_LIMIT = 40;
	public static double SIGNAL_FREQUENCY = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
	public static final double MOMENT_OF_INERTIA = 0.001;

	public static boolean IS_INVERTED = false;

	public static int CORAL_SENSOR_CHANNEL = 0;
	public static double CORAL_SENSOR_DEBOUNCE_TIME = 0.1;

	public static RollerSimulationConstants SIMULATION_CONSTANTS = new RollerSimulationConstants(
		MOMENT_OF_INERTIA,
		RollerSimulationConstants.RollerType.SIMPLE
	);

	public static Roller createEndEffector() {
		return new TalonFXRollerBuilder().withSupplyCurrentLimit(CURRENT_LIMIT)
			.withStatorCurrentLimit(CURRENT_LIMIT)
			.withInverted(IS_INVERTED)
			.withSysIdRoutineConfig(SYS_ID_CONFIG_ROUTINE)
			.withFeedbackConfigs(FEEDBACK_CONFIG)
			.withSignalsFrequency(SIGNAL_FREQUENCY)
			.withArbitraryFeedForward(ARBITRARY_FEEDFORWARD)
			.withSimulationConstants(SIMULATION_CONSTANTS)
			.buildRoller(LOG_PATH, IDs.TalonFXIDs.END_EFFECTOR);
	}

	public static IDigitalInput createCoralSensor() {
		return new ChanneledDigitalInput(new DigitalInput(CORAL_SENSOR_CHANNEL), new Debouncer(CORAL_SENSOR_DEBOUNCE_TIME));
	}

}
