package frc.robot.vision.cameras.limelight.inputs;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import frc.utils.limelight.LimelightHelpers;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class MovingMT1Inputs {

	// Log the full frame so replay preserves 3D orientation and the variable-length fiducial data.
	public long publishTimestampMicros;
	public double[] botPose = new double[0];
	public Pose3d primaryTagPoseInCameraSpace = Pose3d.kZero;

	public void read(String name) {
		var frame = LimelightHelpers.getLimelightDoubleArrayEntry(name, "botpose_wpiblue").getAtomic();
		publishTimestampMicros = frame.timestamp;
		botPose = frame.value;
		primaryTagPoseInCameraSpace = LimelightHelpers.getTargetPose3d_CameraSpace(name);
	}

	public LimelightHelpers.PoseEstimate getEstimate() {
		return LimelightHelpers.getBotPoseEstimate(new TimestampedDoubleArray(publishTimestampMicros, 0, botPose), false);
	}

	public Pose3d getRawPose() {
		return LimelightHelpers.toPose3D(botPose);
	}

}
