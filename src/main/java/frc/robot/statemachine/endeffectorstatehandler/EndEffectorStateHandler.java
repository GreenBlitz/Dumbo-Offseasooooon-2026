package frc.robot.statemachine.endeffectorstatehandler;

import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.hardware.digitalinput.DigitalInputInputsAutoLogged;
import frc.robot.hardware.digitalinput.IDigitalInput;
import frc.robot.statemachine.StateHandler;
import frc.robot.subsystems.roller.Roller;


public class EndEffectorStateHandler extends StateHandler<EndEffectorState> {

	private final Roller roller;
	private final IDigitalInput coralSensor;
	private final DigitalInputInputsAutoLogged coralSensorInputs;

	public EndEffectorStateHandler(String logPath, EndEffectorState startingState, Roller roller, IDigitalInput coralSensor) {
		super(logPath, startingState);
		this.roller = roller;
		this.coralSensor = coralSensor;
		coralSensorInputs = new DigitalInputInputsAutoLogged();
	}

	@Override
	public void update() {
		super.update();
		coralSensor.updateInputs(coralSensorInputs);
	}

	@Override
	protected void runByState(EndEffectorState state) {
		switch (state) {
			case HOLD_OBJECT -> setHoldPower();
			default -> setPower(state);
		}
	}

	public boolean isCoralIn() {
		return coralSensorInputs.debouncedValue;
	}

	private void setPower(EndEffectorState state) {
		CommandScheduler.getInstance().schedule(roller.getCommandsBuilder().setPower(state.getPower()));
	}

	private void setHoldPower() {
		CommandScheduler.getInstance()
			.schedule(roller.getCommandsBuilder().setPower(EndEffectorState.getHoldPower(coralSensorInputs.debouncedValue)));
	}

}
