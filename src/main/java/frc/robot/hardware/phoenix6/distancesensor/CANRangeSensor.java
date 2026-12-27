package frc.robot.hardware.phoenix6.distancesensor;

import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.ParentDevice;
import frc.robot.hardware.phoenix6.Phoenix6Device;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import org.littletonrobotics.junction.Logger;

public class CANRangeSensor extends Phoenix6Device {

	private final CANrange caNrange;

	public CANRangeSensor(String logPath, Phoenix6DeviceID id) {
		super(logPath, id.busChain());
		this.caNrange = new CANrange(id.id(), id.busChain().getCANBus());
	}

	@Override
	public ParentDevice getDevice() {
		return caNrange;
	}

	public double getDistance() {
		return caNrange.getDistance().getValueAsDouble();
	}

	public void log() {
		Logger.recordOutput(getLogPath() + "/Distance", getDistance());
	}

}
