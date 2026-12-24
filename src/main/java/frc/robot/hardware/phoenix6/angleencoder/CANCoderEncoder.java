package frc.robot.hardware.phoenix6.angleencoder;

import com.ctre.phoenix6.hardware.CANcoder;
import frc.robot.hardware.phoenix6.signal.Phoenix6AngleSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6SignalBuilder;
import frc.utils.AngleUnit;
import frc.utils.angle2d.Angle2d;
import frc.robot.hardware.interfaces.IAngleEncoder;
import frc.robot.hardware.phoenix6.BusChain;
import frc.robot.hardware.phoenix6.Phoenix6Device;

public class CANCoderEncoder extends Phoenix6Device implements IAngleEncoder {

	private final CANcoder encoder;
	private final Phoenix6AngleSignal positionSignal;

	public CANCoderEncoder(String logPath, CANcoder encoder, double signalFrequency, BusChain busChain) {
		super(logPath, busChain);
		this.encoder = encoder;
		this.positionSignal = Phoenix6SignalBuilder
			.buildAngleSignal(encoder.getAbsolutePosition(), signalFrequency, AngleUnit.ROTATIONS, busChain);
		encoder.optimizeBusUtilization();
	}

	@Override
	public void setPosition(Angle2d position) {
		encoder.setPosition(position.getRotations());
	}

	@Override
	public Angle2d getPosition() {
		return positionSignal.getLatestValue();
	}

	@Override
	public Phoenix6AngleSignal getPositionSignal() {
		return positionSignal;
	}

	@Override
	public CANcoder getDevice() {
		return encoder;
	}

	@Override
	public void update() {
		this.updateInputs(positionSignal);
	}

}
