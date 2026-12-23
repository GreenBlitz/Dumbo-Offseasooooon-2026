package frc.robot.hardware.interfaces;

import frc.robot.hardware.phoenix6.signal.Phoenix6AngleSignal;
import frc.robot.hardware.signal.AngleSignal;
import frc.utils.angle2d.Angle2d;

public interface IAngleEncoder extends IDevice {

	void setPosition(Angle2d position);

	Angle2d getPosition();

	AngleSignal getPositionSignal();

	void update();

}
