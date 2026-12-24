package frc.robot.statemachine.intakestatehandler.Intakerollers;

import frc.utils.angle2d.Angle2d;

public enum IntakeRollersState {

    IDLE(0),
    INTAKE(-0.6),
    OUTTAKE(0.6),
    SLOW_OUTTAKE(0.4),
    HOLD_ALGAE(0),
    TRANSFER_TO_END_EFFECTOR(0.7);

    private final double power;

    IntakeRollersState(double power){
        this.power = power;
    }

    public double getPower() {
        return power;
    }

}
