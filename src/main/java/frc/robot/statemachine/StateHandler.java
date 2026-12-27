package frc.robot.statemachine;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.utils.utilcommands.InitExecuteCommand;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

public abstract class StateHandler<T extends Enum<T>> {

	protected final String logPath;
	protected T currentState;
	protected T wantedState;

	public StateHandler(String logPath, T startingState) {
		this.logPath = logPath;
		this.currentState = null;
		this.wantedState = startingState;
	}

	public String getLogPath() {
		return logPath;
	}

	public T getCurrentState() {
		return currentState;
	}

	public void setState(T state) {
		wantedState = state;
	}

	public Command setStateInstantCommand(T state) {
		return new InstantCommand(() -> setState(state));
	}

	public Command setStateContinuousCommand(T state) {
		return new InitExecuteCommand(() -> setState(state), () -> {});
	}

	public Command setStateBySupplier(Supplier<T> stateSupplier) {
		return new RunCommand(() -> setState(stateSupplier.get()));
	}

	public void update() {
		if (currentState != wantedState) {
			currentState = wantedState;
			runByState(currentState);
		}
		Logger.recordOutput(getLogPath() + "/currentState", getCurrentState().name());
	}

	protected abstract void runByState(T state);

}
