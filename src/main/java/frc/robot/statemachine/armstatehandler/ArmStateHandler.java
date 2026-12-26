package frc.robot.statemachine.armstatehandler;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.statemachine.StateHandler;
import frc.robot.subsystems.arm.DynamicMotionMagicArm;
import frc.robot.subsystems.constants.arm.ArmConstants;
import frc.utils.angle2d.Angle2d;

import java.util.function.Supplier;

public class ArmStateHandler extends StateHandler<ArmState> {

	private final DynamicMotionMagicArm arm;
	private final Supplier<Double> distanceSupplier;

	public ArmStateHandler(String logPath, ArmState startingState, DynamicMotionMagicArm arm, Supplier<Double> distanceSupplier) {
		super(logPath, startingState);
		this.arm = arm;
		this.distanceSupplier = distanceSupplier;
	}

	@Override
	protected void runByState(ArmState state) {
		switch (state) {
			case STAY_IN_PLACE -> stayInPlace();
			case CORAL_SCORE -> moveToDistanceInterpolatedPosition(state);
			default -> moveToPosition(state);
		}
	}

	private void stayInPlace() {
		CommandScheduler.getInstance().schedule(arm.getCommandsBuilder().stayInPlace());
	}

	private void moveToPosition(ArmState state) {
		CommandScheduler.getInstance()
			.schedule(
				arm.getCommandsBuilder()
					.setTargetPosition(
						state.getPosition(),
						state.getMaxVelocityAngle2dPerSecond(),
						state.getMaxAccelerationAngle2dPerSecondSquared()
					)
			);
	}

	private void moveToDistanceInterpolatedPosition(ArmState state) {
		CommandScheduler.getInstance()
			.schedule(
				arm.getCommandsBuilder()
					.setTargetPosition(
						() -> getDistanceInterpolatedPosition(state),
						state.getMaxVelocityAngle2dPerSecond(),
						state.getMaxAccelerationAngle2dPerSecondSquared()
					)
			);
	}

	private Angle2d getDistanceInterpolatedPosition(ArmState state) {
		return Angle2d.fromDegrees(
			state.getPosition().getDegrees()
				+ (state == ArmState.CORAL_SCORE ? ArmConstants.CORAL_SCORE_DISTANCE_ANGLE_MAP.get(distanceSupplier.get()).getDegrees() : 0)
		);
	}

}
