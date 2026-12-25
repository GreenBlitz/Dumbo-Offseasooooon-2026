package frc.robot.vision.cameras.limelight.inputs;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import frc.utils.Conversions;
import frc.utils.limelight.LimelightHelpers;
import frc.utils.limelight.LimelightHelpers.RawFiducial;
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

	private boolean hasHeader() {
		return botPose.length >= 11;
	}

	public double getLatencyMillis() {
		return hasHeader() ? botPose[6] : 0;
	}

	public int getTagCount() {
		return hasHeader() ? (int) botPose[7] : 0;
	}

	public double getCaptureTimestampSeconds() {
		return Conversions.microSecondsToSeconds(publishTimestampMicros - getLatencyMillis() * 1000.0);
	}

	public LimelightHelpers.PoseEstimate getEstimate(Pose2d robotPose) {
		if (!hasHeader()) {
			return new LimelightHelpers.PoseEstimate();
		}
		// botpose_wpiblue includes tag span, average distance and average area after the tag count.
		return new LimelightHelpers.PoseEstimate(
			robotPose,
			getCaptureTimestampSeconds(),
			getLatencyMillis(),
			getTagCount(),
			botPose[8],
			botPose[9],
			botPose[10],
			getRawFiducials(),
			false
		);
	}

	private RawFiducial[] getRawFiducials() {
		int headerSize = 11;
		int fiducialSize = 7;
		int count = getTagCount();
		if (count <= 0 || botPose.length != headerSize + (long) count * fiducialSize) {
			return new RawFiducial[0];
		}
		RawFiducial[] tags = new RawFiducial[count];
		for (int i = 0; i < count; i++) {
			int offset = headerSize + i * fiducialSize;
			tags[i] = new RawFiducial(
				(int) botPose[offset],
				botPose[offset + 1],
				botPose[offset + 2],
				botPose[offset + 3],
				botPose[offset + 4],
				botPose[offset + 5],
				botPose[offset + 6]
			);
		}
		return tags;
	}

	public Pose3d getRawPose() {
		return LimelightHelpers.toPose3D(botPose);
	}

}
