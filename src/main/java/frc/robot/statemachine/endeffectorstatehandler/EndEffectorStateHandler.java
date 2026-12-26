package frc.robot.statemachine.endeffectorstatehandler;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.statemachine.StateHandler;
import frc.robot.subsystems.roller.Roller;

import java.util.function.BooleanSupplier;

public class EndEffectorStateHandler extends StateHandler<EndEffectorState> {

	private final Roller roller;
	private final BooleanSupplier isHoldingCoralSupplier;

	public EndEffectorStateHandler(String logPath, EndEffectorState startingState, Roller roller, BooleanSupplier isHoldingCoralSupplier) {
		super(logPath, startingState);
		this.roller = roller;
		this.isHoldingCoralSupplier = isHoldingCoralSupplier;
	}

	@Override
	protected void runByState(EndEffectorState state) {
		switch (state) {
			case HOLD_OBJECT -> setHoldPower();
			default -> setPower(state);
		}
	}

	private void setPower(EndEffectorState state) {
		CommandScheduler.getInstance().schedule(roller.getCommandsBuilder().setPower(state.getPower()));
	}

	private void setHoldPower() {
		CommandScheduler.getInstance()
			.schedule(roller.getCommandsBuilder().setPower(EndEffectorState.getHoldPower(isHoldingCoralSupplier.getAsBoolean())));
	}

}
