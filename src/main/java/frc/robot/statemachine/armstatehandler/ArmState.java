package frc.robot.statemachine.armstatehandler;

import frc.robot.subsystems.constants.arm.ArmConstants;
import frc.utils.angle2d.Angle2d;

public enum ArmState {

	STAY_IN_PLACE(Angle2d.fromDegrees(Double.NaN)),
	CLOSED(Angle2d.fromDegrees(213)),
	HALFWAY_CLOSED(Angle2d.fromDegrees(90), Angle2d.fromRotations(2), Angle2d.fromRotations(2)),
	INTAKE(Angle2d.fromDegrees(213)),
	ALGAE_OUTTAKE(Angle2d.fromDegrees(211)),
	PRE_CORAL_SCORE(Angle2d.fromDegrees(81), Angle2d.fromRotations(3), Angle2d.fromRotations(1.5)),
	CORAL_SCORE(Angle2d.fromDegrees(-3), Angle2d.fromRotations(3), Angle2d.fromRotations(1.5)),
	LOW_ALGAE_REMOVE(Angle2d.fromDegrees(-4)),
	HIGH_ALGAE_REMOVE(Angle2d.fromDegrees(35)),
	HOLD_ALGAE(Angle2d.fromDegrees(90.5), Angle2d.fromRotations(3), Angle2d.fromRotations(4)),
	TRANSFER_ALGAE_FROM_INTAKE(Angle2d.fromDegrees(220)),
	PRE_ALGAE_SCORE(Angle2d.fromDegrees(70), Angle2d.fromRotations(2), Angle2d.fromRotations(2)),
	ALGAE_SCORE(Angle2d.fromDegrees(70), Angle2d.fromRotations(2), Angle2d.fromRotations(1));

	private final Angle2d position;
	private final Angle2d maxVelocityAngle2dPerSecond;
	private final Angle2d maxAccelerationAngle2dPerSecondSquared;

	ArmState(Angle2d position, Angle2d maxVelocityAngle2dPerSecond, Angle2d maxAccelerationAngle2dPerSecondSquared) {
		this.position = Angle2d.fromDegrees(position.getDegrees() + ArmConstants.POSITION_OFFSET.getDegrees());
		this.maxVelocityAngle2dPerSecond = maxVelocityAngle2dPerSecond;
		this.maxAccelerationAngle2dPerSecondSquared = maxAccelerationAngle2dPerSecondSquared;
	}

	ArmState(Angle2d position) {
		this(position, ArmConstants.CRUISE_VELOCITY_ANGLES_PER_SECOND, ArmConstants.ACCELERATION_ANGLES_PER_SECOND_SQUARED);
	}

	Angle2d getPosition() {
		return position;
	}

	public Angle2d getMaxVelocityAngle2dPerSecond() {
		return maxVelocityAngle2dPerSecond;
	}

	public Angle2d getMaxAccelerationAngle2dPerSecondSquared() {
		return maxAccelerationAngle2dPerSecondSquared;
	}

}
