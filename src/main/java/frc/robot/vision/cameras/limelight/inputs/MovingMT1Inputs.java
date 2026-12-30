package frc.robot.vision.cameras.limelight.inputs;

import edu.wpi.first.math.geometry.Pose3d;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class MovingMT1Inputs extends MTInputs {

	public Pose3d lensPose = new Pose3d();

	public boolean isZeroCameraPoseConfirmed = false;

}
