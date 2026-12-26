package frc.robot.statemachine.intakestatehandler;

import frc.robot.statemachine.StateHandler;
import frc.robot.statemachine.intakestatehandler.Intakerollersstatehandler.IntakeRollersStateHandler;
import frc.robot.statemachine.intakestatehandler.pivotstatehandler.PivotStateHandler;

public class IntakeStateHandler extends StateHandler<IntakeState> {

	private final PivotStateHandler pivotStateHandler;
	private final IntakeRollersStateHandler rollersStateHandler;

	public IntakeStateHandler(
		String logPath,
		IntakeState startingState,
		PivotStateHandler pivotStateHandler,
		IntakeRollersStateHandler rollersStateHandler
	) {
		super(logPath, startingState);
		this.pivotStateHandler = pivotStateHandler;
		this.rollersStateHandler = rollersStateHandler;
	}

	@Override
	protected void runByState(IntakeState state) {
		setPivotAndRollerStates(state);
	}

	private void setPivotAndRollerStates(IntakeState state) {
		pivotStateHandler.setState(state.getPivotState());
		rollersStateHandler.setState(state.getRollersState());
	}

}
