package frc.robot.statemachine.intakestatehandler.pivot;

import frc.utils.angle2d.Angle2d;

public enum PivotState {

    SAY_IN_PLACE(Angle2d.fromDegrees(Double.NaN)),
    CLOSED(Angle2d.fromDegrees(0)),
    INTAKE(Angle2d.fromDegrees(0)),
    OUTTAKE(Angle2d.fromDegrees(0)),
    HOLD_ALGAE(Angle2d.fromDegrees(0)),
    TRANSFER_TO_END_EFFECTOR(Angle2d.fromDegrees(0));

    private final Angle2d pivotPosition;

    PivotState(Angle2d pivotPosition){
        this.pivotPosition = pivotPosition;
    }

    public Angle2d getPivotPosition() {
        return pivotPosition;
    }

}
