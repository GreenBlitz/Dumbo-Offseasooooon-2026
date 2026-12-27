package frc.robot.statemachine.elevatorstatehandler;

import frc.robot.subsystems.constants.Elevator.ElevatorConstants;
import frc.robot.subsystems.constants.arm.ArmConstants;
import frc.utils.angle2d.Angle2d;

public enum ElevatorState {

	STAY_IN_PLACE(Double.NaN),
	CLOSED(0),
	INTAKE(0),
	PRE_CORAL_SCORE(0),
	CORAL_SCORE(0),
	LOW_ALGAE_REMOVE(0),
	HIGH_ALGAE_REMOVE(0),
	TRANSFER_ALGAE_FROM_INTAKE(0),
	PRE_ALGAE_SCORE(0),
	ALGAE_SCORE(0);

	private final double heightMeters;
	private final double maxVelocityMetersPerSecond;
	private final double maxAccelerationMetersPerSecondSquared;


	ElevatorState(double heightMeters, double maxVelocityMetersPerSecond, double maxAccelerationMetersPerSecondSquared) {
		this.heightMeters = heightMeters;
		this.maxVelocityMetersPerSecond = maxVelocityMetersPerSecond;
		this.maxAccelerationMetersPerSecondSquared = maxAccelerationMetersPerSecondSquared;
	}

	ElevatorState(double heightMeters) {
		this(heightMeters, ElevatorConstants.CRUISE_VELOCITY_METERS_PER_SECOND, ElevatorConstants.ACCELERATION_METERS_PER_SECOND_SQUARED);
	}

	double getHeightMeters() {
		return heightMeters;
	}

	public double getMaxVelocityMetersPerSecond() {
		return maxVelocityMetersPerSecond;
	}

	public double getMaxAccelerationMetersPerSecondSquared() {
		return maxAccelerationMetersPerSecondSquared;
	}

}
