package frc.robot.statemachine.intakestatehandler.Intakerollers;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.statemachine.StateHandler;
import frc.robot.subsystems.roller.Roller;

public class IntakeRollersStateHandler extends StateHandler<IntakeRollersState> {

    Roller rollers;

    public IntakeRollersStateHandler(String logPath, IntakeRollersState startingState) {
        super(logPath, startingState);
    }


    @Override
    protected void runByState(IntakeRollersState state) {
        if (currentState != newState){
            setPower(state.getPower());
            currentState = newState;
        }
    }

    private void setPower(double power){
        CommandScheduler.getInstance().schedule(rollers.getCommandsBuilder().setPower(power));
    }

}
