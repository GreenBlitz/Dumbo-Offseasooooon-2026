package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import frc.robot.vision.cameras.CameraMount;
import frc.robot.vision.cameras.limelight.Limelight.CameraType;

import java.util.Optional;

/** Robot-relative WPILib poses. Only moving mounts keep a history of measured joint positions. */
final class LimelightMount {

	private static final double HISTORY_SECONDS = 2.0;

	private final CameraMount mount;
	private final TimeInterpolatableBuffer<CameraMount.Sample> history;
	private Pose3d currentPose;

	LimelightMount(CameraMount mount) {
		this.mount = mount;
		currentPose = mount.getReferencePose();
		history = mount.isMoving() ? TimeInterpolatableBuffer.createBuffer(HISTORY_SECONDS) : null;
	}

	CameraType getType() {
		return mount.isMoving() ? CameraType.MOVING : CameraType.STILL;
	}

	Pose3d getReferencePose() {
		return mount.getReferencePose();
	}

	Pose3d getCurrentPose() {
		return currentPose;
	}

	void update(double timestampSeconds) {
		if (!mount.isMoving()) {
			return;
		}
		var samples = history.getInternalBuffer();
		if (!samples.isEmpty() && timestampSeconds == samples.lastKey()) {
			return;
		}
		if (!samples.isEmpty() && timestampSeconds < samples.lastKey()) {
			history.clear();
		}
		CameraMount.Sample sample = mount.sample();
		history.addSample(timestampSeconds, sample);
		currentPose = sample.getPose();
	}

	Optional<Pose3d> getPoseAt(double timestampSeconds) {
		if (!Double.isFinite(timestampSeconds)) {
			return Optional.empty();
		}
		if (!mount.isMoving()) {
			return Optional.of(currentPose);
		}
		// WPILib otherwise clamps out-of-range timestamps to the nearest endpoint.
		var samples = history.getInternalBuffer();
		if (samples.isEmpty() || timestampSeconds < samples.firstKey() || timestampSeconds > samples.lastKey()) {
			return Optional.empty();
		}
		return history.getSample(timestampSeconds).map(CameraMount.Sample::getPose);
	}

	static Pose3d compensate(Pose3d reportedPose, Pose3d referencePose, Pose3d capturePose) {
		if (referencePose.equals(capturePose)) {
			return reportedPose;
		}
		Transform3d reference = new Transform3d(Pose3d.kZero, referencePose);
		return reportedPose.transformBy(reference).transformBy(new Transform3d(capturePose, Pose3d.kZero));
	}

	boolean exceedsSpeedLimits(double timestamp, double maxMetersPerSecond, double maxRadiansPerSecond) {
		if (!mount.isMoving() || (Double.isInfinite(maxMetersPerSecond) && Double.isInfinite(maxRadiansPerSecond))) {
			return false;
		}
		var samples = history.getInternalBuffer();
		var before = samples.floorEntry(timestamp);
		var after = samples.higherEntry(timestamp);
		if (after == null) {
			after = before;
			before = samples.lowerEntry(timestamp);
		}
		if (before == null || after == null) {
			return false;
		}
		double dt = after.getKey() - before.getKey();
		Transform3d delta = new Transform3d(before.getValue().getPose(), after.getValue().getPose());
		return delta.getTranslation().getNorm() > maxMetersPerSecond * dt || delta.getRotation().getAngle() > maxRadiansPerSecond * dt;
	}

}
