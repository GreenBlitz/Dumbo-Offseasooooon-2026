package frc.robot.statemachine.intakestatehandler;

import frc.robot.IDs;
import frc.robot.hardware.phoenix6.distancesensor.CANRangeSensor;
import frc.robot.statemachine.StateMachineConstants;
import frc.utils.angle2d.Angle2d;

public class IntakeConstants {

	public static final double DISTANCE_FROM_ALGAE_SENSOR_TO_CONSIDER_ALGAE_IN_METERS = 0.1;
	public static final Angle2d MAXIMUM_PIVOT_ANGLE_TO_CONSIDER_ALGAE_IN = Angle2d.fromDegrees(45);

	public static CANRangeSensor buildAlgaeSensor() {
		return new CANRangeSensor(StateMachineConstants.LOG_PATH_PREFIX + "/IntakeStateHandler/AlgaeSensor", IDs.CANRangeIDs.ALGAE_SENSOR);
	}

}
