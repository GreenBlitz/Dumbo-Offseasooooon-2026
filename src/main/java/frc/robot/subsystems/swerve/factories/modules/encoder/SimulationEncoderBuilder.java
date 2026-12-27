package frc.robot.subsystems.swerve.factories.modules.encoder;

import frc.robot.hardware.empties.EmptyAngleEncoder;
import frc.robot.hardware.interfaces.IAngleEncoder;

public class SimulationEncoderBuilder {

	public static IAngleEncoder buildEncoder(String logPath) {
		return new EmptyAngleEncoder(logPath);
	}

}
