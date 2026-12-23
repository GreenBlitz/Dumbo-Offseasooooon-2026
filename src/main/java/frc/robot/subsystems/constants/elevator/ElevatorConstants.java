package frc.robot.subsystems.constants.elevator;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import frc.robot.IDs;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.hardware.phoenix6.motors.TalonFXFollowerConfig;
import frc.robot.subsystems.arm.ArmSimulationConstants;
import frc.robot.subsystems.arm.DynamicMotionMagicArm;
import frc.robot.subsystems.arm.TalonFXArmBuilder;
import frc.utils.angle2d.Angle2d;

public class ElevatorConstants {

    public static String LOG_PATH = RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Elevator";

    public static FeedbackConfigs FEEDBACK_CONFIG = new FeedbackConfigs();
    public static final Slot0Configs REAL_SLOT = new Slot0Configs();
    public static final Slot0Configs SIMULATION_SLOT = new Slot0Configs();
    public static final Slot0Configs FOLLOWER_SLOT = new Slot0Configs();
    public static final TalonFXFollowerConfig FOLLOWER_CONFIG = new TalonFXFollowerConfig();
    public static final TalonFXFollowerConfig.TalonFXFollowerID FOLLOWER_ID = new TalonFXFollowerConfig.TalonFXFollowerID(LOG_PATH + "Slave",IDs.TalonFXIDs.ELEVATOR_SLAVE, MotorAlignmentValue.Aligned);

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
        REAL_SLOT.GravityType = GravityTypeValue.Elevator_Static;
        REAL_SLOT.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;

        SIMULATION_SLOT.kP = 1;
        SIMULATION_SLOT.kI = 0;
        SIMULATION_SLOT.kD = 0;
        SIMULATION_SLOT.kG = 0;
        SIMULATION_SLOT.kS = 0;
        SIMULATION_SLOT.GravityType = GravityTypeValue.Elevator_Static;

        FOLLOWER_CONFIG.followerIDs = new TalonFXFollowerConfig.TalonFXFollowerID[]{FOLLOWER_ID};
        if (Robot.ROBOT_TYPE.isReal()) {
            FOLLOWER_SLOT.kP = 0.3;
            FOLLOWER_SLOT.kI = 0;
            FOLLOWER_SLOT.kD = 0;
            FOLLOWER_SLOT.kV = 0.0735;
            FOLLOWER_SLOT.kA = 0.012081;
            FOLLOWER_SLOT.kS = 0.24;
        }
        else {
            FOLLOWER_SLOT.kP = 0.4;
            FOLLOWER_SLOT.kI = 0;
            FOLLOWER_SLOT.kD = 0;
            FOLLOWER_SLOT.kV = 0.1385;
            FOLLOWER_SLOT.kA = 0;
            FOLLOWER_SLOT.kS = 0;
        }
    }

    public static double ARBITRARY_FEEDFORWARD = 0;
    public static double CURRENT_LIMIT = 40;
    public static double SIGNAL_FREQUENCY = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
    public static final double MOMENT_OF_INERTIA = 0.001;

    public static boolean IS_INVERTED = false;

    public static final Angle2d MAXIMUM_POSITION = Angle2d.fromDegrees(55);
    public static final Angle2d MINIMUM_POSITION = Angle2d.fromDegrees(0);

    public static final Angle2d FORWARD_SOFTWARE_LIMIT = Angle2d.fromDegrees(50);
    public static final Angle2d REVERSE_SOFTWARE_LIMIT = Angle2d.fromDegrees(1);

    public static final double WHEEL_DIAMETER = 0.2;

    public static final double ARM_LENGTH_METERS = 0.6;

    public static final Angle2d MAX_VELOCITY_ANGLES_PER_SECOND = Angle2d.fromDegrees(50);
    public static final Angle2d MAX_ACCELERATION_ANGLES_PER_SECOND_SQUARED = Angle2d.fromDegrees(10);

    public static ArmSimulationConstants SIMULATION_CONSTANTS = new ArmSimulationConstants(
            MAXIMUM_POSITION,
            MINIMUM_POSITION,
            MINIMUM_POSITION,
            MOMENT_OF_INERTIA,
            ARM_LENGTH_METERS
    );

    public static DynamicMotionMagicArm createElevator() {
        TalonFXArmBuilder talonFXArmBuilder = new TalonFXArmBuilder().withSupplyCurrentLimit(CURRENT_LIMIT)
                .withStatorCurrentLimit(CURRENT_LIMIT)
                .withInverted(IS_INVERTED)
                .withFeedbackConfigs(FEEDBACK_CONFIG)
                .withSlotsConfig(REAL_SLOT, SIMULATION_SLOT)
                .withSignalsFrequency(SIGNAL_FREQUENCY)
                .withArbitraryFeedForward(ARBITRARY_FEEDFORWARD)
                .withForwardSoftwareLimit(FORWARD_SOFTWARE_LIMIT)
                .withReverseSoftwareLimit(REVERSE_SOFTWARE_LIMIT)
                .withSimulationConstants(SIMULATION_CONSTANTS);
        FOLLOWER_CONFIG.motorConfig.Slot0 = FOLLOWER_SLOT;
        FOLLOWER_CONFIG.motorConfig.CurrentLimits = talonFXArmBuilder.config.CurrentLimits;
        FOLLOWER_CONFIG.motorConfig.Feedback = talonFXArmBuilder.config.Feedback;
        FOLLOWER_CONFIG.motorConfig.MotorOutput = talonFXArmBuilder.config.MotorOutput;
        FOLLOWER_CONFIG.motorConfig.SoftwareLimitSwitch = talonFXArmBuilder.config.SoftwareLimitSwitch;
        FOLLOWER_CONFIG.motorConfig.MotionMagic = talonFXArmBuilder.config.MotionMagic;
        return talonFXArmBuilder.withTalonFXFollowerConfig(FOLLOWER_CONFIG).buildDynamicMotionMagicArm(LOG_PATH,IDs.TalonFXIDs.ELEVATOR_MASTER,MAX_VELOCITY_ANGLES_PER_SECOND,MAX_ACCELERATION_ANGLES_PER_SECOND_SQUARED);
    }

}
