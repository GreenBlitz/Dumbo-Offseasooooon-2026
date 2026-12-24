package frc.robot.statemachine;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import org.littletonrobotics.junction.Logger;

public abstract class StateHandler<T extends Enum<T>> {

    protected final String logPath;
    protected T currentState;
    protected T newState;

    public StateHandler(String logPath, T startingState) {
        this.logPath = logPath;
        this.currentState = null;
        this.newState = startingState;
    }

    public String getLogPath() {
        return logPath;
    }

    public T getCurrentState() {
        return currentState;
    }

    public void setState(T state) {
        currentState = state;
    }

    public InstantCommand setStateInstantCommand(T state) {
        return new InstantCommand(() -> currentState = state);
    }

    public RunCommand setStateContinuousCommand(T state) {
        return new RunCommand(() -> currentState = state);
    }

    public void log() {
        Logger.recordOutput(getLogPath() + "/currentState", getCurrentState().name());
    }

    public void periodic() {
        log();
        runByState(newState);
    }

    protected abstract void runByState(T state);

}
