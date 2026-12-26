package frc.robot.statemachine.intakestatehandler.Intakerollersstatehandler;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.statemachine.StateHandler;
import frc.robot.subsystems.roller.Roller;

public class IntakeRollersStateHandler extends StateHandler<IntakeRollersState> {

	private final Roller rollers;

	public IntakeRollersStateHandler(String logPath, IntakeRollersState startingState, Roller rollers) {
		super(logPath, startingState);
		this.rollers = rollers;
	}

	@Override
	protected void runByState(IntakeRollersState state) {
		setPower(state.getPower());
	}

	private void setPower(double power) {
		CommandScheduler.getInstance().schedule(rollers.getCommandsBuilder().setPower(power));
	}

}
