package frc.robot.statemachine.endeffectorstatehandler;

public enum EndEffectorState {

	STOP(0),
	CORAL_INTAKE(0.7),
	ALGAE_REMOVE_FROM_REEF(-0.9),
	ALGAE_INTAKE_FROM_FLOOR(-0.9),
//    BRANCH_OUTTAKE(-0.6),
	CORAL_OUTTAKE(-0.6),
	HOLD_OBJECT(Double.NaN),
	ALGAE_OUTTAKE(0.7),
	ALGAE_SCORE(0.8),
	TRANSFER_ALGAE_FROM_INTAKE(-0.9);

	private static final double CORAL_HOLD_POWER = 0.02;
	private static final double ALGAE_HOLD_POWER = -0.02;

	public static double getHoldPower(boolean isHoldingCoral) {
		return isHoldingCoral ? CORAL_HOLD_POWER : ALGAE_HOLD_POWER;
	}

	private final double power;

	EndEffectorState(double power) {
		this.power = power;
	}

	public double getPower() {
		return power;
	}

}
