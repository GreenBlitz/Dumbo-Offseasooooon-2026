package frc.robot.vision.objectdetection.tracking;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import frc.robot.vision.objectdetection.configuration.ObjectTrackingConfig;
import frc.utils.TimedValue;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import java.util.Optional;
import java.util.function.Supplier;

/** Detector-owned history of read-only pose samples. Only interpolate inside the measured time range. */
final class TrackingPoseHistory {

	@AutoLog
	public static class TrackingPoseInputs {

		public Pose2d pose = Pose2d.kZero;
		public double timestampSeconds = Double.NaN;

	}

	private final TrackingPoseInputsAutoLogged inputs = new TrackingPoseInputsAutoLogged();
	private final Supplier<Optional<TimedValue<Pose2d>>> samples;
	private final TimeInterpolatableBuffer<Pose2d> history;
	private final double maximumGapSeconds;

	TrackingPoseHistory(ObjectTrackingConfig config, Supplier<Optional<TimedValue<Pose2d>>> samples) {
		this.samples = samples;
		maximumGapSeconds = config.maximumPoseGapSeconds();
		history = TimeInterpolatableBuffer.createBuffer(config.expirationSeconds() + maximumGapSeconds);
	}

	Optional<Pose2d> update(double nowSeconds) {
		// Replay the same motion evidence even if the robot's live signal timestamps are unavailable.
		inputs.pose = Pose2d.kZero;
		inputs.timestampSeconds = Double.NaN;
		if (!Logger.hasReplaySource()) {
			samples.get().ifPresent(sample -> {
				inputs.pose = sample.getValue();
				inputs.timestampSeconds = sample.getTimestamp();
			});
		}
		Logger.processInputs("ObjectDetection/Tracking/Motion", inputs);
		var pose = inputs.pose;
		double timestamp = inputs.timestampSeconds;
		var buffer = history.getInternalBuffer();
		if (
			!isFinite(pose)
				|| !Double.isFinite(nowSeconds)
				|| !Double.isFinite(timestamp)
				|| timestamp < 0
				|| Math.abs(nowSeconds - timestamp) > maximumGapSeconds
		) {
			history.clear();
			return Optional.empty();
		}
		if (!buffer.isEmpty() && (timestamp < buffer.lastKey() || timestamp - buffer.lastKey() > maximumGapSeconds)) {
			history.clear();
			history.addSample(timestamp, pose);
			return Optional.empty();
		}
		history.addSample(timestamp, pose);
		return timestamp <= nowSeconds ? Optional.of(pose) : sampleAt(nowSeconds);
	}

	static boolean isFinite(Pose2d pose) {
		return Double.isFinite(pose.getTranslation().getNorm()) && Double.isFinite(pose.getRotation().getRadians());
	}

	Optional<Pose2d> sampleAt(double timestamp) {
		var buffer = history.getInternalBuffer();
		if (buffer.isEmpty() || !Double.isFinite(timestamp) || timestamp < buffer.firstKey() || timestamp > buffer.lastKey()) {
			return Optional.empty();
		}
		return history.getSample(timestamp);
	}

}
