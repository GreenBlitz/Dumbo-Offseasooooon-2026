package frc.robot.vision.objectdetection.tracking;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.DetectionKey;
import frc.robot.vision.objectdetection.tracking.ObjectAssociation.Group;
import frc.robot.vision.objectdetection.tracking.ObjectAssociation.Measurement;
import frc.utils.TimedValue;
import frc.utils.math.FieldMath;
import frc.utils.math.ToleranceMath;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.TreeMap;
import java.util.TreeSet;
import java.util.function.BiFunction;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;

/** Tracks field-relative horizontal motion. The supplied pose history is read-only and must cover the capture timestamp. */
public class ObjectTracker {

	private final ObjectTrackingConfig config;
	private final BiFunction<Double, Set<Double>, Optional<Pose2d>> updatePoses;
	private final DoubleFunction<Optional<Pose2d>> poseAt;
	private final Map<Double, Optional<Pose2d>> posesByCaptureTime = new HashMap<>();
	private final TreeMap<Double, Map<String, List<DetectedObjectObservation>>> pending = new TreeMap<>();
	private final Set<DetectionKey> pendingKeys = new HashSet<>();
	private final List<Track> tracks = new ArrayList<>();
	private List<TrackedObject> confirmed = List.of();
	private int nextID;
	private long dropped;
	private long droppedLate;
	private double processedThroughSeconds = Double.NEGATIVE_INFINITY;
	private double previousTimeSeconds = Double.NEGATIVE_INFINITY;
	private Pose2d previousPose;

	public ObjectTracker(ObjectTrackingConfig config, DoubleFunction<Optional<Pose2d>> poseAt) {
		this(config, (now, captureTimes) -> poseAt.apply(now), poseAt);
	}

	private ObjectTracker(
		ObjectTrackingConfig config,
		BiFunction<Double, Set<Double>, Optional<Pose2d>> updatePoses,
		DoubleFunction<Optional<Pose2d>> poseAt
	) {
		this.config = config;
		this.updatePoses = updatePoses;
		this.poseAt = poseAt;
	}

	/** Use actual timestamped robot samples when the existing estimator clamps requests outside its history. */
	public static ObjectTracker fromSamples(ObjectTrackingConfig config, Supplier<Optional<TimedValue<Pose2d>>> samples) {
		return fromSamples(config, samples, timestamp -> Optional.empty());
	}

	public static ObjectTracker fromSamples(
		ObjectTrackingConfig config,
		Supplier<Optional<TimedValue<Pose2d>>> samples,
		DoubleFunction<Optional<Pose2d>> estimatedPoseAt
	) {
		var history = new TrackingPoseHistory(config, samples, estimatedPoseAt);
		return new ObjectTracker(config, history::update, history::sampleAt);
	}

	public void update(double nowSeconds, List<DetectedObjectObservation> observations) {
		update(nowSeconds, observations, Double.NEGATIVE_INFINITY);
	}

	/** Process a window early once every active source has delivered a capture strictly beyond its end. */
	public void update(double nowSeconds, List<DetectedObjectObservation> observations, double earliestCameraCapture) {
		// Query the estimator once per distinct exposure, including queued images and existing track anchors.
		var captureTimes = new TreeSet<>(pending.keySet());
		tracks.forEach(track -> captureTimes.add(track.lastMeasurement.time()));
		observations.forEach(observation -> captureTimes.add(observation.timestampSeconds()));
		var current = updatePoses.apply(nowSeconds, captureTimes).filter(TrackingPoseHistory::isFinite);
		if (current.isEmpty()) {
			reset();
			processedThroughSeconds = nowSeconds;
			logTracks();
			return;
		}
		Pose2d pose = current.get();
		// Pose history can clamp pre-start or pre-reset requests to its oldest sample. Require observed coverage.
		if (previousPose == null || nowSeconds < previousTimeSeconds || jumped(pose)) {
			reset();
			processedThroughSeconds = Math.nextDown(nowSeconds);
		}
		previousPose = pose;
		previousTimeSeconds = nowSeconds;

		posesByCaptureTime.clear();
		for (Track track : tracks) {
			capturePose(track.lastMeasurement.time()).ifPresent(track::applyPoseRevision);
		}
		observations.stream().sorted(ObjectAssociation.OBSERVATION_ORDER).forEach(observation -> enqueue(observation, nowSeconds));
		var alignment = config.alignment();
		while (!pending.isEmpty()) {
			double end = pending.firstKey() + alignment.windowSeconds();
			boolean allCamerasAdvanced = end < earliestCameraCapture && end <= nowSeconds;
			if (!allCamerasAdvanced && end + alignment.delaySeconds() > nowSeconds) {
				break;
			}
			processWindow();
		}
		// A capture inside the delivery budget can still be in flight or queued. Only retain private matching state.
		// Never expose an expired track or associate a capture taken after expiration.
		double expirationCutoff = nowSeconds - alignment.windowSeconds() - alignment.delaySeconds();
		tracks.removeIf(track -> track.expired(expirationCutoff));
		confirmed = tracks.stream()
			.filter(track -> !track.expired(nowSeconds) && track.hits >= config.confirmationHits())
			.map(track -> track.snapshot(pose, nowSeconds))
			.toList();
		logTracks();
	}

	private void logTracks() {
		Logger.recordOutput("ObjectDetection/Tracking/Dropped", dropped);
		Logger.recordOutput("ObjectDetection/Tracking/DroppedLate", droppedLate);
		Logger.recordOutput("ObjectDetection/Tracking/IDs", confirmed.stream().mapToInt(TrackedObject::id).toArray());
		Logger.recordOutput(
			"ObjectDetection/Tracking/Positions",
			confirmed.stream().map(TrackedObject::robotRelativePosition).toArray(Translation2d[]::new)
		);
		Logger.recordOutput(
			"ObjectDetection/Tracking/Velocities",
			confirmed.stream().map(TrackedObject::velocityMetersPerSecond).toArray(Translation2d[]::new)
		);
	}

	private Optional<Pose2d> capturePose(double time) {
		return posesByCaptureTime.computeIfAbsent(time, timestamp -> poseAt.apply(timestamp).filter(TrackingPoseHistory::isFinite));
	}

	private void enqueue(DetectedObjectObservation observation, double nowSeconds) {
		double time = observation.timestampSeconds();
		DetectionKey key = observation.key();
		if (
			!Double.isFinite(time)
				|| time > nowSeconds
				|| nowSeconds >= time + config.expirationSeconds()
				|| pendingKeys.contains(key)
				|| capturePose(time).isEmpty()
		) {
			dropped++;
			return;
		}
		if (time <= processedThroughSeconds) {
			droppedLate++;
			dropped++;
			return;
		}

		// Latency subtraction can give two different exposures the same timestamp. Keep one complete image per camera.
		var frame = pending.getOrDefault(time, Map.of()).get(key.source());
		if (frame != null) {
			int order = ObjectAssociation.EXPOSURE_ORDER.compare(key, frame.get(0).key());
			if (order < 0) {
				dropped++;
				return;
			}
			if (order > 0) {
				dropped += frame.size();
				frame.forEach(old -> pendingKeys.remove(old.key()));
				frame.clear();
			}
		}
		if (pendingKeys.size() >= config.alignment().capacity()) {
			dropped++;
			return;
		}
		pendingKeys.add(key);
		var frames = pending.computeIfAbsent(time, timestamp -> new HashMap<>());
		frames.computeIfAbsent(key.source(), name -> new ArrayList<>()).add(observation);
	}

	private void processWindow() {
		double start = pending.firstKey();
		var groups = ObjectAssociation.group(pollWindow(start), config.alignment().distanceMeters());
		tracks.removeIf(track -> track.expired(start));
		int[] matches = MinimumCostAssignment.match(tracks, groups, Track::distance);
		for (int i = 0; i < groups.size(); i++) {
			if (matches[i] < 0) {
				tracks.add(new Track(groups.get(i)));
			} else {
				tracks.get(matches[i]).correct(groups.get(i));
			}
		}
	}

	private Iterable<List<Measurement>> pollWindow(double start) {
		double end = start + config.alignment().windowSeconds();
		var byCamera = new TreeMap<String, List<Measurement>>();
		while (!pending.isEmpty() && pending.firstKey() <= end) {
			// Keep simultaneous captures together when any camera starts its next exposure.
			var captures = pending.firstEntry();
			if (!Collections.disjoint(byCamera.keySet(), captures.getValue().keySet())) {
				end = Math.nextDown(captures.getKey());
				break;
			}
			pending.pollFirstEntry();
			// A delayed vision update may have revised the fused pose while the image was queued.
			var pose = capturePose(captures.getKey());
			for (var entry : captures.getValue().entrySet()) {
				var frame = entry.getValue();
				frame.forEach(observation -> pendingKeys.remove(observation.key()));
				if (pose.isEmpty()) {
					dropped += frame.size();
					continue;
				}
				byCamera.put(entry.getKey(), frame.stream().map(observation -> new Measurement(observation, pose.get())).toList());
			}
		}
		processedThroughSeconds = end;
		return byCamera.values();
	}

	private boolean jumped(Pose2d pose) {
		return !ToleranceMath.isNear(previousPose.getTranslation(), pose.getTranslation(), config.maximumPoseStepMeters())
			|| Math.abs(pose.getRotation().minus(previousPose.getRotation()).getRadians()) > config.maximumHeadingStepRadians();
	}

	public List<TrackedObject> getTrackedObjects() {
		return confirmed;
	}

	public void remove(int id) {
		tracks.removeIf(track -> track.id == id);
		confirmed = confirmed.stream().filter(track -> track.id() != id).toList();
	}

	public void reset() {
		tracks.clear();
		pending.clear();
		pendingKeys.clear();
		confirmed = List.of();
		processedThroughSeconds = previousTimeSeconds;
		previousPose = null;
	}

	private class Track {

		private final int id = nextID++;
		private final DetectedObjectType type;
		private int hits = 1;
		private Measurement lastMeasurement;
		private Translation2d position;
		private Translation2d velocity = Translation2d.kZero;
		private List<DetectionKey> evidence;

		private Track(Group group) {
			type = group.best().observation().type();
			position = group.best().position();
			lastMeasurement = group.best();
			evidence = group.evidence();
		}

		/** A change to an existing capture pose moves the reference frame of both the measured and filtered states. */
		private void applyPoseRevision(Pose2d revisedPose) {
			var originalPose = lastMeasurement.capturePose();
			if (originalPose.equals(revisedPose)) {
				return;
			}
			var relative = FieldMath.getRelativeTranslation(originalPose, position);
			position = FieldMath.getTranslationRelativeToZero(revisedPose, relative);
			velocity = velocity.rotateBy(revisedPose.getRotation().minus(originalPose.getRotation()));
			lastMeasurement = new Measurement(lastMeasurement.observation(), revisedPose);
		}

		private boolean expired(double time) {
			return time >= lastMeasurement.time() + config.expirationSeconds();
		}

		private Translation2d predict(double time) {
			return position.plus(velocity.times(time - lastMeasurement.time()));
		}

		private double distance(Group group) {
			Measurement measurement = group.best();
			double elapsedSeconds = measurement.time() - lastMeasurement.time();
			// Gate physical displacement between measurements. Smoothing lag only affects the prediction cost.
			double maximumDistance = config.associationDistanceMeters() + config.maximumSpeedMetersPerSecond() * elapsedSeconds;
			if (
				!type.equals(measurement.observation().type())
					|| elapsedSeconds <= 0
					|| expired(measurement.time())
					|| !ToleranceMath.isNear(lastMeasurement.position(), measurement.position(), maximumDistance)
			) {
				return Double.POSITIVE_INFINITY;
			}
			return predict(measurement.time()).getDistance(measurement.position());
		}

		private void correct(Group group) {
			double time = group.best().time();
			var predicted = predict(time);
			var residual = group.best().position().minus(predicted);
			position = predicted.plus(residual.times(config.alpha()));
			velocity = velocity.plus(residual.times(config.beta() / (time - lastMeasurement.time())));
			if (velocity.getNorm() > config.maximumSpeedMetersPerSecond()) {
				velocity = velocity.times(config.maximumSpeedMetersPerSecond() / velocity.getNorm());
			}
			lastMeasurement = group.best();
			evidence = group.evidence();
			hits++;
		}

		private TrackedObject snapshot(Pose2d pose, double nowSeconds) {
			var relative = FieldMath.getRelativeTranslation(pose, predict(nowSeconds));
			var robotVelocity = velocity.rotateBy(pose.getRotation().unaryMinus());
			return new TrackedObject(id, type, relative, robotVelocity, lastMeasurement.time(), hits, evidence);
		}

	}

}
