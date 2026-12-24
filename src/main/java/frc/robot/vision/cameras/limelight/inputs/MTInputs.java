package frc.robot.vision.cameras.limelight.inputs;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import frc.utils.limelight.LimelightHelpers;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class MTInputs {

	public long publishTimestampMicros;
	public Pose3d rawPose = Pose3d.kZero;
	// Replaying a changed bracket must still undo the original on-camera calibration.
	public Pose3d referencePose = Pose3d.kZero;
	// Store the complete NT payload, including tag counts and variable-length raw fiducials, for replay.
	public double[] botPose = new double[0];

	public void read(TimestampedDoubleArray frame, Pose3d referencePose) {
		this.referencePose = referencePose;
		publishTimestampMicros = frame.timestamp;
		botPose = frame.value;
		rawPose = LimelightHelpers.toPose3D(botPose);
	}

	/** Fiducial distToRobot is relative to the configured reference, not the moving camera's actual mount. */
	public LimelightHelpers.PoseEstimate getEstimate(boolean isMegaTag2) {
		return LimelightHelpers.getBotPoseEstimate(new TimestampedDoubleArray(publishTimestampMicros, 0, botPose), isMegaTag2);
	}

}
