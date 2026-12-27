package frc.robot.statemachine;

import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Robot;
import frc.robot.statemachine.armstatehandler.ArmState;
import frc.robot.statemachine.armstatehandler.ArmStateHandler;
import frc.robot.statemachine.elevatorstatehandler.ElevatorState;
import frc.robot.statemachine.elevatorstatehandler.ElevatorStateHandler;
import frc.robot.statemachine.endeffectorstatehandler.EndEffectorState;
import frc.robot.statemachine.endeffectorstatehandler.EndEffectorStateHandler;
import frc.robot.statemachine.intakestatehandler.IntakeConstants;
import frc.robot.statemachine.intakestatehandler.IntakeState;
import frc.robot.statemachine.intakestatehandler.IntakeStateHandler;
import frc.robot.statemachine.intakestatehandler.Intakerollersstatehandler.IntakeRollersState;
import frc.robot.statemachine.intakestatehandler.Intakerollersstatehandler.IntakeRollersStateHandler;
import frc.robot.statemachine.intakestatehandler.pivotstatehandler.PivotState;
import frc.robot.statemachine.intakestatehandler.pivotstatehandler.PivotStateHandler;
import frc.robot.subsystems.constants.endeffector.EndEffectorConstants;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.states.SwerveState;
import frc.utils.utilcommands.CommandUtils;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

public class RobotCommander extends StateHandler<RobotState> {

	private final Robot robot;
	private final Swerve swerve;

	private final ElevatorStateHandler elevatorStateHandler;
	private final ArmStateHandler armStateHandler;
	private final EndEffectorStateHandler endEffectorStateHandler;
	private final IntakeStateHandler intakeStateHandler;

	private final String logPath;
	private Boolean isInDefenceMode;

	public RobotCommander(String logPath, Robot robot) {
		super(logPath, RobotState.STAY_IN_PLACE);
		this.robot = robot;
		this.swerve = robot.getSwerve();
		this.isInDefenceMode = false;

		this.elevatorStateHandler = new ElevatorStateHandler(logPath + "/ElevatorStateHandler", ElevatorState.STAY_IN_PLACE);
		this.armStateHandler = new ArmStateHandler(
			logPath + "/ArmStateHandler",
			ArmState.STAY_IN_PLACE,
			robot.getArm(),
			() -> ScoringHelpers.getDistanceFromScoringTarget(robot.getPoseEstimator().getEstimatedPose())
		);
		this.endEffectorStateHandler = new EndEffectorStateHandler(
			logPath + "/EndEffectorStateHandler",
			EndEffectorState.STOP,
			robot.getEndEffector(),
			EndEffectorConstants.createCoralSensor()
		);

		PivotStateHandler pivotStateHandler = new PivotStateHandler(
			logPath + "/IntakeStateHandler/PivotStateHandler",
			PivotState.SAY_IN_PLACE,
			robot.getPivot()
		);
		IntakeRollersStateHandler intakeRollersStateHandler = new IntakeRollersStateHandler(
			logPath + "/IntakeStateHandler/IntakeRollersStateHandler",
			IntakeRollersState.IDLE,
			robot.getIntakeRollers()
		);

		this.intakeStateHandler = new IntakeStateHandler(
			logPath + "/IntakeStateHandler",
			IntakeState.STAY_IN_PLACE,
			pivotStateHandler,
			intakeRollersStateHandler,
			IntakeConstants.buildAlgaeSensor()
		);
		this.logPath = logPath;

		this.currentState = RobotState.STAY_IN_PLACE;
		Logger.recordOutput(logPath + "/CurrentState", RobotState.STAY_IN_PLACE);
	}

	@Override
	protected void runByState(RobotState state) {
		switch (state){
			case STAY_IN_PLACE -> stayInPlace();
			case DRIVE -> neutral();
			case CORAL_INTAKE -> ;
			case CORAL_OUTTAKE -> ;
			case ELEVATOR_OPENING -> ;
			case ARM_PRE_CORAL_SCORE -> ;
			case PRE_CORAL_SCORE -> ;
			case CORAL_SCORE_WITHOUT_RELEASE -> ;
			case CORAL_SCORE -> ;
			case ALGAE_REMOVE -> ;
			case ALGAE_OUTTAKE_FROM_END_EFFECTOR -> ;
			case ALGAE_OUTTAKE_FROM_INTAKE -> ;
			case ALGAE_INTAKE -> ;
			case TRANSFER_ALGAE_TO_END_EFFECTOR -> ;
			case HOLD_ALGAE -> ;
			case PRE_ALGAE_SCORE -> ;
			case ALGAE_SCORE -> ;
		}
	}

	@Override
	public void update() {
		super.update();
		Logger.recordOutput(logPath + "/isRunningIndependently", isRunningIndependently());
	}

	public boolean isRunningIndependently() {
		return swerve.isRunningIndependently()
			|| robot.getArm().isRunningIndependently()
			|| robot.getEndEffector().isRunningIndependently()
			|| robot.getPivot().isRunningIndependently()
			|| robot.getIntakeRollers().isRunningIndependently();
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
		return driveWith(state, setStateContinuousCommand(state));
	}

	private void stayInPlace() {
		elevatorStateHandler.setState(ElevatorState.STAY_IN_PLACE);
		armStateHandler.setState(ArmState.STAY_IN_PLACE);
		endEffectorStateHandler.setState(EndEffectorState.STOP);
		intakeStateHandler.setState(IntakeState.STAY_IN_PLACE);
	}

	private void neutral() {
		elevatorStateHandler.setState(ElevatorState.CLOSED);
		armStateHandler.setState(ArmState.CLOSED);
		endEffectorStateHandler.setState(EndEffectorState.STOP);
		intakeStateHandler.setState(IntakeState.IDLE);
	}

	private void coralIntake() {
				CommandScheduler.getInstance().schedule(new SequentialCommandGroup(
						new ParallelCommandGroup(
								elevatorStateHandler.setStateContinuousCommand(ElevatorState.INTAKE),
								armStateHandler.setStateInstantCommand(ArmState.INTAKE),
								endEffectorStateHandler.setStateInstantCommand(EndEffectorState.CORAL_INTAKE)
						).until(endEffectorStateHandler::isCoralIn),
						new WaitCommand(StateMachineConstants.INTAKE_TIME_AFTER_BEAM_BREAK_SECONDS),
						new ParallelCommandGroup(
								elevatorStateHandler.setStateInstantCommand(ElevatorState.CLOSED),
								armStateHandler.setStateInstantCommand(ArmState.CLOSED),
								endEffectorStateHandler.setStateInstantCommand(EndEffectorState.HOLD_OBJECT)
						)
				));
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
