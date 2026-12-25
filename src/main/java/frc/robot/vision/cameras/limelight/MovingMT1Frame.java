package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import frc.robot.vision.cameras.limelight.inputs.MovingMT1Inputs;
import frc.utils.Conversions;
import frc.utils.limelight.LimelightHelpers;
import frc.utils.limelight.LimelightHelpers.PoseEstimate;
import frc.utils.limelight.LimelightHelpers.RawFiducial;

// Decode the logged MT1 frame once, retaining 3D orientation until the mount offset is removed.
record MovingMT1Frame(
	Pose3d cameraPose,
	Pose3d primaryTagPoseInCameraSpace,
	double timestampSeconds,
	double latency,
	int tagCount,
	double tagSpan,
	double avgTagDist,
	double avgTagArea,
	RawFiducial[] rawFiducials
) {

	private static final int HEADER_SIZE = 11;
	private static final int FIDUCIAL_SIZE = 7;

	static MovingMT1Frame fromInputs(MovingMT1Inputs inputs) {
		double[] data = inputs.botPose;
		if (data.length < HEADER_SIZE) {
			return new MovingMT1Frame(Pose3d.kZero, inputs.primaryTagPoseInCameraSpace, 0, 0, 0, 0, 0, 0, new RawFiducial[0]);
		}
		double latencyMillis = data[6];
		int tagCount = (int) data[7];
		double capture = Conversions.microSecondsToSeconds(inputs.publishTimestampMicros - latencyMillis * 1000.0);
		return new MovingMT1Frame(
			LimelightHelpers.toPose3D(data),
			inputs.primaryTagPoseInCameraSpace,
			capture,
			latencyMillis,
			tagCount,
			data[8],
			data[9],
			data[10],
			getRawFiducials(data, tagCount)
		);
	}

	PoseEstimate getEstimate(Pose2d robotPose) {
		return new PoseEstimate(robotPose, timestampSeconds, latency, tagCount, tagSpan, avgTagDist, avgTagArea, rawFiducials, false);
	}

	private static RawFiducial[] getRawFiducials(double[] botPose, int count) {
		if (count <= 0 || botPose.length != HEADER_SIZE + (long) count * FIDUCIAL_SIZE) {
			return new RawFiducial[0];
		}
		RawFiducial[] tags = new RawFiducial[count];
		for (int i = 0; i < count; i++) {
			int offset = HEADER_SIZE + i * FIDUCIAL_SIZE;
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

}
