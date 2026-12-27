package frc.robot.statemachine;

import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Robot;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.states.SwerveState;
import frc.utils.utilcommands.CommandUtils;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

public class RobotCommander extends StateHandler<RobotState> {

	private final Robot robot;
	private final Swerve swerve;

	private final String logPath;
	private Boolean isInDefenceMode;

	public RobotCommander(String logPath, Robot robot) {
		super(logPath, RobotState.STAY_IN_PLACE);
		this.robot = robot;
		this.swerve = robot.getSwerve();
		this.isInDefenceMode = false;

		this.logPath = logPath;

		this.currentState = RobotState.STAY_IN_PLACE;
		Logger.recordOutput(logPath + "/CurrentState", RobotState.STAY_IN_PLACE);

//		setDefaultCommand();
	}

	@Override
	protected void runByState(RobotState state) {}

	@Override
	public void update() {
		super.update();
		Logger.recordOutput(logPath + "/isRunningIndependently", isRunningIndependently());
	}

	public boolean isRunningIndependently() {
		return swerve.isRunningIndependently();
	}

	public Command driveWith(RobotState state, Command command) {
		Command swerveDriveCommand = CommandUtils.dynamicChooseBetweenTwoCommands(
			() -> isInDefenceMode,
			swerve.getCommandsBuilder().pointWheelsInX(),
			swerve.getCommandsBuilder().driveByDriversInputs(state.getSwerveState())
		);
		return command.deadlineFor(swerveDriveCommand);
	}

	public Command driveWithChangingState(RobotState state, Command command, Supplier<SwerveState> swerveState) {
		Command swerveDriveCommand = CommandUtils.dynamicChooseBetweenTwoCommands(
			() -> isInDefenceMode,
			swerve.getCommandsBuilder().pointWheelsInX(),
			swerve.getCommandsBuilder().driveByDriversInputsWithChangingState(() -> swerveState.get())
		);
		return command.deadlineFor(swerveDriveCommand);
	}

	public Command driveWith(RobotState state) {
		return driveWith(state, setStateInstantCommand(state));
	}

	private Command stayInPlace() {
		return new ParallelCommandGroup();
	}

	private Command neutral() {
		return new ParallelCommandGroup();
	}

	private Command endState(RobotState state) {
		return switch (state) {
			case STAY_IN_PLACE -> driveWith(RobotState.STAY_IN_PLACE);
			default -> driveWith(RobotState.DRIVE);
		};
	}

	public void setIsInDefenceMode(Boolean isInDefenceMode) {
		this.isInDefenceMode = isInDefenceMode;
	}

}
