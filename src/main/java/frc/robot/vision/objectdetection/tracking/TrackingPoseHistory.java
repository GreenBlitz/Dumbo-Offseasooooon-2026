package frc.robot.vision.objectdetection.tracking;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import frc.utils.TimedValue;
import frc.utils.math.ToleranceMath;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.Optional;
import java.util.Set;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;

/** Detector-owned history of read-only pose samples. Only interpolate inside the measured time range. */
final class TrackingPoseHistory {

	public record CapturePose(double timestampSeconds, Pose2d pose) {}

	private static final CapturePose[] NO_CAPTURES = new CapturePose[0];

	@AutoLog
	public static class TrackingPoseInputs {

		public Pose2d pose = Pose2d.kZero;
		public double timestampSeconds = Double.NaN;
		public CapturePose[] captures = NO_CAPTURES;

	}

	private final TrackingPoseInputsAutoLogged inputs = new TrackingPoseInputsAutoLogged();
	private final Supplier<Optional<TimedValue<Pose2d>>> samples;
	private final DoubleFunction<Optional<Pose2d>> estimatedPoseAt;
	private final TimeInterpolatableBuffer<Pose2d> history;
	private final double maximumGapSeconds;

	TrackingPoseHistory(
		ObjectTrackingConfig config,
		Supplier<Optional<TimedValue<Pose2d>>> samples,
		DoubleFunction<Optional<Pose2d>> estimatedPoseAt
	) {
		this.samples = samples;
		this.estimatedPoseAt = estimatedPoseAt;
		maximumGapSeconds = config.maximumPoseGapSeconds();
		history = TimeInterpolatableBuffer.createBuffer(config.expirationSeconds() + maximumGapSeconds);
	}

	Optional<Pose2d> update(double nowSeconds, Set<Double> captureTimes) {
		updateInputs(captureTimes);
		var pose = inputs.pose;
		double timestamp = inputs.timestampSeconds;
		var buffer = history.getInternalBuffer();
		if (!isValidSample(pose, timestamp, nowSeconds)) {
			history.clear();
			return Optional.empty();
		}
		if (!buffer.isEmpty() && (timestamp < buffer.lastKey() || timestamp - buffer.lastKey() > maximumGapSeconds)) {
			history.clear();
			history.addSample(timestamp, pose);
			return Optional.empty();
		}
		history.addSample(timestamp, pose);
		for (var capture : inputs.captures) {
			if (isCovered(capture.timestampSeconds(), timestamp) && isFinite(capture.pose())) {
				history.addSample(capture.timestampSeconds(), capture.pose());
			}
		}
		return timestamp <= nowSeconds ? Optional.of(pose) : sampleAt(nowSeconds);
	}

	private void updateInputs(Set<Double> captureTimes) {
		// Replay the same motion evidence even if the robot's live signal timestamps are unavailable.
		inputs.pose = Pose2d.kZero;
		inputs.timestampSeconds = Double.NaN;
		inputs.captures = NO_CAPTURES;
		if (!Logger.hasReplaySource()) {
			samples.get().ifPresent(sample -> {
				inputs.pose = sample.getValue();
				inputs.timestampSeconds = sample.getTimestamp();
				inputs.captures = readCapturePoses(captureTimes, inputs.timestampSeconds);
			});
		}
		Logger.processInputs("ObjectDetection/Tracking/Motion", inputs);
	}

	private boolean isValidSample(Pose2d pose, double timestamp, double nowSeconds) {
		return isFinite(pose)
			&& Double.isFinite(nowSeconds)
			&& Double.isFinite(timestamp)
			&& timestamp >= 0
			&& Math.abs(nowSeconds - timestamp) <= maximumGapSeconds;
	}

	/** Interpolating across a vision correction would smear the correction over a robot loop. Sample the exact capture instead. */
	private CapturePose[] readCapturePoses(Set<Double> captureTimes, double latestSeconds) {
		if (captureTimes.isEmpty()) {
			return NO_CAPTURES;
		}
		var captures = new ArrayList<CapturePose>();
		for (double time : captureTimes) {
			if (time < latestSeconds && isCovered(time, latestSeconds)) {
				estimatedPoseAt.apply(time).filter(TrackingPoseHistory::isFinite).ifPresent(pose -> captures.add(new CapturePose(time, pose)));
			}
		}
		return captures.toArray(NO_CAPTURES);
	}

	// The latest sample may still be waiting to enter the buffer when we query the estimator.
	private boolean isCovered(double timestamp, double latestSeconds) {
		var buffer = history.getInternalBuffer();
		return !buffer.isEmpty() && Double.isFinite(timestamp) && ToleranceMath.isInRange(timestamp, buffer.firstKey(), latestSeconds);
	}

	static boolean isFinite(Pose2d pose) {
		return Double.isFinite(pose.getTranslation().getNorm()) && Double.isFinite(pose.getRotation().getRadians());
	}

	Optional<Pose2d> sampleAt(double timestamp) {
		var buffer = history.getInternalBuffer();
		if (buffer.isEmpty() || !isCovered(timestamp, buffer.lastKey())) {
			return Optional.empty();
		}
		return history.getSample(timestamp);
	}

}
