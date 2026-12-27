package frc.robot.statemachine.intakestatehandler;

import frc.robot.statemachine.intakestatehandler.Intakerollersstatehandler.IntakeRollersState;
import frc.robot.statemachine.intakestatehandler.pivotstatehandler.PivotState;

public enum IntakeState {

	STAY_IN_PLACE(PivotState.SAY_IN_PLACE, IntakeRollersState.IDLE),
	IDLE(PivotState.CLOSED, IntakeRollersState.IDLE),
	CLOSED(PivotState.CLOSED, IntakeRollersState.IDLE),
	INTAKE(PivotState.INTAKE, IntakeRollersState.INTAKE),
	OUTTAKE(PivotState.OUTTAKE, IntakeRollersState.OUTTAKE),
	HOLD_ALGAE(PivotState.HOLD_ALGAE, IntakeRollersState.IDLE),
	PUSH_ALGAE_OUT(PivotState.HOLD_ALGAE, IntakeRollersState.SLOW_OUTTAKE),
	TRANSFER_TO_END_EFFECTOR_WITHOUT_RELEASE(PivotState.TRANSFER_TO_END_EFFECTOR, IntakeRollersState.IDLE),
	TRANSFER_TO_END_EFFECTOR_WITH_RELEASE(PivotState.TRANSFER_TO_END_EFFECTOR, IntakeRollersState.TRANSFER_TO_END_EFFECTOR);

	private final PivotState pivotState;
	private final IntakeRollersState rollersState;

	IntakeState(PivotState pivotState, IntakeRollersState rollersState) {
		this.pivotState = pivotState;
		this.rollersState = rollersState;
	}

	public PivotState getPivotState() {
		return pivotState;
	}

	public IntakeRollersState getRollersState() {
		return rollersState;
	}

}
