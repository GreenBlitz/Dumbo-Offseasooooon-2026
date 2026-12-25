package frc.robot.vision.cameras.limelight.inputs;

import edu.wpi.first.math.geometry.Pose3d;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class MovingMT1Inputs {

	// Preserve the full 3D pose and all fiducials from the same MT1 frame for replay.
	public double[] botPose = new double[0];
	public long publishTimestampMicros;

	public Pose3d primaryTagPoseInCameraSpace = new Pose3d();

}
