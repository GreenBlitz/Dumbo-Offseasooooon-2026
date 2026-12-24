package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import frc.robot.vision.cameras.CameraMount;
import frc.robot.vision.cameras.limelight.Limelight.CameraType;
import frc.utils.time.TimeUtil;

import java.util.Optional;

/** Keeps Limelight calibration coordinates at the API boundary and does rigid-body math in WPILib coordinates. */
final class LimelightMount {

	private static final double HISTORY_SECONDS = 2.0;

	private final CameraMount mount;
	private final TimeInterpolatableBuffer<CameraMount.Sample> history;
	private final Transform3d reference;
	private Pose3d currentPose;

	LimelightMount(CameraMount mount) {
		this.mount = mount;
		CameraMount.Sample initial = mount.sample();
		this.currentPose = initial.getPose();
		this.reference = new Transform3d(Pose3d.kZero, currentPose);
		if (mount.isMoving()) {
			history = TimeInterpolatableBuffer.createBuffer(HISTORY_SECONDS);
			history.addSample(TimeUtil.getCurrentTimeSeconds(), initial);
		} else {
			history = null;
		}
	}

	CameraType getType() {
		return mount.isMoving() ? CameraType.MOVING : CameraType.STILL;
	}

	Pose3d getCurrentPose() {
		return convertCoordinates(currentPose);
	}

	void update() {
		if (mount.isMoving()) {
			CameraMount.Sample sample = mount.sample();
			history.addSample(TimeUtil.getCurrentTimeSeconds(), sample);
			currentPose = sample.getPose();
		}
	}

	Optional<Pose3d> getPoseAt(double timestampSeconds) {
		return getWpilibPoseAt(timestampSeconds).map(LimelightMount::convertCoordinates);
	}

	Optional<Pose3d> getRobotPoseAt(Pose3d reportedPose, double timestampSeconds) {
		// Undo the fixed calibration used by MegaTag, then remove the actual mount at exposure.
		return getWpilibPoseAt(timestampSeconds)
			.map(capturePose -> reportedPose.transformBy(reference).transformBy(new Transform3d(capturePose, Pose3d.kZero)));
	}

	Rotation3d getReferenceOrientation(Rotation3d robotOrientation) {
		if (!mount.isMoving()) {
			return robotOrientation;
		}
		// MegaTag2 needs the orientation of the frame in which its fixed calibration is valid.
		Rotation3d cameraOrientation = currentPose.getRotation().rotateBy(robotOrientation);
		return reference.getRotation().unaryMinus().rotateBy(cameraOrientation);
	}

	private Optional<Pose3d> getWpilibPoseAt(double timestampSeconds) {
		if (!mount.isMoving()) {
			return Optional.of(currentPose);
		}
		// WPILib otherwise clamps out-of-range timestamps to the nearest endpoint.
		var samples = history.getInternalBuffer();
		if (!Double.isFinite(timestampSeconds) || timestampSeconds < samples.firstKey() || timestampSeconds > samples.lastKey()) {
			return Optional.empty();
		}
		return history.getSample(timestampSeconds).map(CameraMount.Sample::getPose);
	}

	/** CameraPoseCalibration uses right-positive Y and upward-positive pitch. The same sign changes convert in both directions. */
	static Pose3d convertCoordinates(Pose3d pose) {
		Rotation3d rotation = pose.getRotation();
		return new Pose3d(
			new Translation3d(pose.getX(), -pose.getY(), pose.getZ()),
			new Rotation3d(rotation.getX(), -rotation.getY(), rotation.getZ())
		);
	}

}
