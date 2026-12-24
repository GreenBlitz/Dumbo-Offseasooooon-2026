package frc.robot.statemachine;

import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Robot;
import frc.robot.subsystems.GBSubsystem;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.states.SwerveState;
import frc.robot.subsystems.swerve.states.aimassist.AimAssist;
import frc.utils.utilcommands.CommandUtils;
import org.littletonrobotics.junction.Logger;

import java.util.Set;
import java.util.function.Supplier;

public class RobotCommander extends GBSubsystem {

	private final Robot robot;
	private final Swerve swerve;

	private RobotState currentState;
	private final String logPath;
	private Boolean isInDefenceMode;

	public RobotCommander(String logPath, Robot robot) {
		super(logPath);
		this.robot = robot;
		this.swerve = robot.getSwerve();
		this.isInDefenceMode = false;

		this.logPath = logPath;

		this.currentState = RobotState.STAY_IN_PLACE;
		Logger.recordOutput(logPath + "/CurrentState", RobotState.STAY_IN_PLACE);

//		setDefaultCommand();
	}

	public RobotState getCurrentState() {
		return currentState;
	}

	public boolean isRunningIndependently() {
		return swerve.isRunningIndependently();
	}

	public void update() {
		Logger.recordOutput(logPath + "/isRunningIndependently", isRunningIndependently());
	}

	public Command setState(RobotState robotState) {
		return asSubsystemCommand(switch (robotState) {
			case STAY_IN_PLACE -> stayInPlace();
			case NEUTRAL -> neutral();
		}, robotState);
	}

	public Command driveWith(RobotState state, Command command) {
		Command swerveDriveCommand = CommandUtils.dynamicChooseBetweenTwoCommands(
				() -> isInDefenceMode,
				swerve.getCommandsBuilder().pointWheelsInX(),
				swerve.getCommandsBuilder().driveByDriversInputs(state.getSwerveState())
		);
		Command wantedCommand = command.deadlineFor(swerveDriveCommand);
		return asSubsystemCommand(wantedCommand, state);
	}

	public Command driveWithChangingState(RobotState state, Command command, Supplier<SwerveState> swerveState) {
		Command swerveDriveCommand = CommandUtils.dynamicChooseBetweenTwoCommands(
				() -> isInDefenceMode,
				swerve.getCommandsBuilder().pointWheelsInX(),
				swerve.getCommandsBuilder().driveByDriversInputsWithChangingState(() -> swerveState.get())
		);
		Command wantedCommand = command.deadlineFor(swerveDriveCommand);
		return asSubsystemCommand(wantedCommand, state);
	}

	public Command driveWith(RobotState state) {
		return driveWith(state, setState(state));
	}

	private Command stayInPlace() {
		return new ParallelCommandGroup();
	}

	private Command neutral() {
		return new ParallelCommandGroup();
	}

	private Command asSubsystemCommand(Command command, RobotState state) {
		return new ParallelCommandGroup(
				asSubsystemCommand(command, state.name()),
				new InstantCommand(() -> currentState = state),
				new InstantCommand(() -> Logger.recordOutput(logPath + "/CurrentState", state))
		);
	}

	private Command endState(RobotState state) {
		return switch (state) {
			case STAY_IN_PLACE -> driveWith(RobotState.STAY_IN_PLACE);
			case NEUTRAL ->
					driveWith(RobotState.NEUTRAL);

		};
	}

	public void setIsInDefenceMode(Boolean isInDefenceMode) {
		this.isInDefenceMode = isInDefenceMode;
	}


}
