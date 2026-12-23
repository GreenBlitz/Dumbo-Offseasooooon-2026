package frc.robot.hardware.empties;

import com.ctre.phoenix6.StatusSignal;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6AngleSignal;
import frc.robot.hardware.signal.AngleSignal;
import frc.robot.hardware.signal.supplied.SuppliedAngleSignal;
import frc.utils.AngleUnit;
import frc.utils.angle2d.Angle2d;
import frc.robot.hardware.interfaces.IAngleEncoder;

public class EmptyAngleEncoder extends EmptyDevice implements IAngleEncoder {

	public EmptyAngleEncoder(String logPath) {
		super(logPath);
	}

	@Override
	public void setPosition(Angle2d position) {}

	@Override
	public Angle2d getPosition() {
		return new Angle2d();
	}

	@Override
	public AngleSignal getPositionSignal() {
		return new SuppliedAngleSignal("yaw",() -> 0.0,AngleUnit.ROTATIONS);
	}

	@Override
	public void update() {}

}
