package frc.robot.statemachine.intakestatehandler.pivotstatehandler;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.statemachine.StateHandler;
import frc.robot.subsystems.arm.Arm;
import frc.utils.angle2d.Angle2d;

public class PivotStateHandler extends StateHandler<PivotState> {

	private final Arm pivot;

	public PivotStateHandler(String logPath, PivotState startingState, Arm pivot) {
		super(logPath, startingState);
		this.pivot = pivot;
	}

	@Override
	protected void runByState(PivotState state) {
		switch (state) {
			case SAY_IN_PLACE -> stayInPlace();
			case CLOSED, INTAKE, OUTTAKE, HOLD_ALGAE, TRANSFER_TO_END_EFFECTOR -> goToPosition(state.getPivotPosition());
		}
	}

	private void goToPosition(Angle2d targetPosition) {
		CommandScheduler.getInstance().schedule(pivot.getCommandsBuilder().setTargetPosition(targetPosition));
	}

	private void stayInPlace() {
		CommandScheduler.getInstance().schedule(pivot.getCommandsBuilder().stayInPlace());
	}

	public boolean isBehindPosition(Angle2d position) {
		return pivot.isBehindPosition(position);
	}

}
