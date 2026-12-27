package frc.robot.statemachine.intakestatehandler;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.hardware.phoenix6.distancesensor.CANRangeSensor;
import frc.robot.statemachine.StateHandler;
import frc.robot.statemachine.intakestatehandler.Intakerollersstatehandler.IntakeRollersStateHandler;
import frc.robot.statemachine.intakestatehandler.pivotstatehandler.PivotState;
import frc.robot.statemachine.intakestatehandler.pivotstatehandler.PivotStateHandler;
import org.littletonrobotics.junction.Logger;

public class IntakeStateHandler extends StateHandler<IntakeState> {

	private final PivotStateHandler pivotStateHandler;
	private final IntakeRollersStateHandler rollersStateHandler;
	private final CANRangeSensor caNrange;

	public IntakeStateHandler(
		String logPath,
		IntakeState startingState,
		PivotStateHandler pivotStateHandler,
		IntakeRollersStateHandler rollersStateHandler,
		CANRangeSensor caNrange
	) {
		super(logPath, startingState);
		this.pivotStateHandler = pivotStateHandler;
		this.rollersStateHandler = rollersStateHandler;
		this.caNrange = caNrange;
	}

	@Override
	protected void runByState(IntakeState state) {
		setPivotAndRollerStates(state);
	}

	private void setPivotAndRollerStates(IntakeState state) {
		if (state == IntakeState.IDLE && isAlgaeIn()) {
			pivotStateHandler.setState(PivotState.HOLD_ALGAE);
		} else {
			pivotStateHandler.setState(state.getPivotState());
		}
		rollersStateHandler.setState(state.getRollersState());
	}

	public Command intake() {
		return new SequentialCommandGroup(
			setStateContinuousCommand(IntakeState.INTAKE).until(this::isAlgaeIn),
			setStateInstantCommand(IntakeState.IDLE)
		);
	}

	public Command outtake() {
		return new SequentialCommandGroup(
			setStateContinuousCommand(IntakeState.OUTTAKE).until(() -> !isAlgaeIn()),
			setStateInstantCommand(IntakeState.IDLE)
		);
	}

	public boolean isAlgaeIn() {
		return caNrange.getDistance() < IntakeConstants.DISTANCE_FROM_ALGAE_SENSOR_TO_CONSIDER_ALGAE_IN_METERS
			&& pivotStateHandler.isBehindPosition(IntakeConstants.MAXIMUM_PIVOT_ANGLE_TO_CONSIDER_ALGAE_IN);
	}

	@Override
	public void update() {
		super.update();
		caNrange.log();
		Logger.recordOutput(getLogPath() + "/IsAlgaeIn", isAlgaeIn());
	}

}
