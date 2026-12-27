package frc.robot.statemachine.elevatorstatehandler;

import frc.robot.statemachine.StateHandler;

public class ElevatorStateHandler extends StateHandler<ElevatorState> {

	public ElevatorStateHandler(String logPath, ElevatorState startingState) {
		super(logPath, startingState);
	}

	@Override
	protected void runByState(ElevatorState state) {}

}
