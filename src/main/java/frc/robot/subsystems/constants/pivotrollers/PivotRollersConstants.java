package frc.robot.subsystems.constants.pivotrollers;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.IDs;
import frc.robot.RobotConstants;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmSimulationConstants;
import frc.robot.subsystems.arm.TalonFXArmBuilder;
import frc.robot.subsystems.roller.Roller;
import frc.robot.subsystems.roller.RollerSimulationConstants;
import frc.robot.subsystems.roller.TalonFXRollerBuilder;
import frc.utils.angle2d.Angle2d;

public class PivotRollersConstants {

    public static String LOG_PATH = RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/PivotRollers";
    public static Phoenix6DeviceID ID = IDs.TalonFXIDs.PIVOT_ROLLERS;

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

    public static RollerSimulationConstants SIMULATION_CONSTANTS = new RollerSimulationConstants(
            MOMENT_OF_INERTIA,
            RollerSimulationConstants.RollerType.SIMPLE
    );

    public static Roller createPivotRollers() {
        return new TalonFXRollerBuilder().withSupplyCurrentLimit(CURRENT_LIMIT)
                .withStatorCurrentLimit(CURRENT_LIMIT)
                .withInverted(IS_INVERTED)
                .withSysIdRoutineConfig(SYS_ID_CONFIG_ROUTINE)
                .withFeedbackConfigs(FEEDBACK_CONFIG)
                .withSignalsFrequency(SIGNAL_FREQUENCY)
                .withArbitraryFeedForward(ARBITRARY_FEEDFORWARD)
                .withSimulationConstants(SIMULATION_CONSTANTS)
                .buildRoller(LOG_PATH, ID);
    }

}
