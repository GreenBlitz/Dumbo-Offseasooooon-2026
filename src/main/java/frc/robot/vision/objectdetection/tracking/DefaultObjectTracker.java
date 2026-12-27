package frc.robot.vision.objectdetection.tracking;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.configuration.ObjectTrackingConfig;
import frc.robot.vision.objectdetection.interfaces.ObjectTracker;
import frc.robot.vision.objectdetection.observations.DetectionKey;
import frc.robot.vision.objectdetection.observations.TrackedObject;
import frc.robot.vision.objectdetection.tracking.ObjectAssociation.Group;
import frc.robot.vision.objectdetection.tracking.ObjectAssociation.Measurement;
import frc.utils.TimedValue;
import frc.utils.math.FieldMath;
import frc.utils.math.ToleranceMath;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.TreeMap;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;

/** Tracks field-relative horizontal motion. The supplied pose history is read-only and must cover the capture timestamp. */
public class DefaultObjectTracker implements ObjectTracker {

	private final ObjectTrackingConfig config;
	private final DoubleFunction<Optional<Pose2d>> currentPose;
	private final DoubleFunction<Optional<Pose2d>> poseAt;
	private final TreeMap<Double, List<Measurement>> pending = new TreeMap<>();
	private final Set<DetectionKey> pendingKeys = new HashSet<>();
	private final List<Track> tracks = new ArrayList<>();
	private List<TrackedObject> confirmed = List.of();
	private int nextID;
	private long dropped;
	private double closedThrough = Double.NEGATIVE_INFINITY;
	private double previousTime = Double.NEGATIVE_INFINITY;
	private Pose2d previousPose;

	public DefaultObjectTracker(ObjectTrackingConfig config, DoubleFunction<Optional<Pose2d>> poseAt) {
		this(config, poseAt, poseAt);
	}

	private DefaultObjectTracker(
		ObjectTrackingConfig config,
		DoubleFunction<Optional<Pose2d>> currentPose,
		DoubleFunction<Optional<Pose2d>> poseAt
	) {
		this.config = config;
		this.currentPose = currentPose;
		this.poseAt = poseAt;
	}

	/** Use actual timestamped robot samples when the existing estimator clamps requests outside its history. */
	public static DefaultObjectTracker fromSamples(ObjectTrackingConfig config, Supplier<Optional<TimedValue<Pose2d>>> samples) {
		var history = new TrackingPoseHistory(config, samples);
		return new DefaultObjectTracker(config, history::update, history::sampleAt);
	}

	@Override
	public void update(double nowSeconds, List<DetectedObjectObservation> observations) {
		Optional<Pose2d> current = currentPose.apply(nowSeconds).filter(TrackingPoseHistory::isFinite);
		if (current.isEmpty()) {
			reset();
			closedThrough = nowSeconds;
			logTracks();
			return;
		}
		Pose2d pose = current.get();
		// Pose history can clamp pre-start or pre-reset requests to its oldest sample. Require observed coverage.
		if (previousPose == null || nowSeconds < previousTime || jumped(pose)) {
			reset();
			closedThrough = Math.nextDown(nowSeconds);
		}
		previousPose = pose;
		previousTime = nowSeconds;

		var poses = new HashMap<Double, Optional<Pose2d>>();
		observations.stream().sorted(ObjectAssociation.OBSERVATION_ORDER).forEach(observation -> enqueue(observation, nowSeconds, poses));
		var alignment = config.alignment();
		while (!pending.isEmpty() && pending.firstKey() + alignment.windowSeconds() + alignment.delaySeconds() <= nowSeconds) {
			processWindow();
		}
		// A capture inside the delivery budget can still be in flight or queued. Only retain private matching state.
		// Never expose an expired track or associate a capture taken after expiration.
		double processedThrough = nowSeconds - alignment.windowSeconds() - alignment.delaySeconds();
		tracks.removeIf(track -> track.expired(processedThrough));
		confirmed = tracks.stream()
			.filter(track -> !track.expired(nowSeconds) && track.hits >= config.confirmationHits())
			.map(track -> track.snapshot(pose, nowSeconds))
			.toList();
		logTracks();
	}

	private void logTracks() {
		Logger.recordOutput("ObjectDetection/Tracking/Dropped", dropped);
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

	private void enqueue(DetectedObjectObservation observation, double nowSeconds, Map<Double, Optional<Pose2d>> poses) {
		double time = observation.timestampSeconds();
		if (
			!Double.isFinite(time)
				|| time <= closedThrough
				|| time > nowSeconds
				|| nowSeconds >= time + config.expirationSeconds()
				|| pendingKeys.size() >= config.alignment().capacity()
				|| pendingKeys.contains(observation.key())
		) {
			dropped++;
			return;
		}
		var cameraTimePose = poses.computeIfAbsent(time, timestamp -> poseAt.apply(timestamp).filter(TrackingPoseHistory::isFinite));
		if (cameraTimePose.isEmpty()) {
			dropped++;
			return;
		}
		var relativePosition = observation.robotRelativeObjectTranslation().toTranslation2d();
		var position = FieldMath.getTranslationRelativeToZero(cameraTimePose.get(), relativePosition);
		pendingKeys.add(observation.key());
		pending.computeIfAbsent(time, timestamp -> new ArrayList<>()).add(new Measurement(observation, position));
	}

	private void processWindow() {
		double start = pending.firstKey();
		double end = start + config.alignment().windowSeconds();
		var byCamera = new TreeMap<String, List<Measurement>>();
		while (!pending.isEmpty() && pending.firstKey() <= end) {
			// Keep simultaneous captures together when any camera starts its next exposure.
			var captures = pending.firstEntry();
			if (captures.getValue().stream().anyMatch(measurement -> byCamera.containsKey(measurement.source()))) {
				end = Math.nextDown(captures.getKey());
				break;
			}
			for (Measurement measurement : pending.pollFirstEntry().getValue()) {
				pendingKeys.remove(measurement.observation().key());
				byCamera.computeIfAbsent(measurement.source(), name -> new ArrayList<>()).add(measurement);
			}
		}
		closedThrough = end;
		var groups = ObjectAssociation.group(byCamera.values(), config.alignment().distanceMeters());
		tracks.removeIf(track -> track.expired(start));
		int[] matches = ObjectAssociation.match(tracks, groups, Track::distance);
		for (int i = 0; i < groups.size(); i++) {
			if (matches[i] < 0) {
				tracks.add(new Track(groups.get(i)));
			} else {
				tracks.get(matches[i]).correct(groups.get(i));
			}
		}
	}

	private boolean jumped(Pose2d pose) {
		return !ToleranceMath.isNear(previousPose.getTranslation(), pose.getTranslation(), config.maximumPoseStepMeters())
			|| Math.abs(pose.getRotation().minus(previousPose.getRotation()).getRadians()) > config.maximumHeadingStepRadians();
	}

	@Override
	public List<TrackedObject> getTrackedObjects() {
		return confirmed;
	}

	@Override
	public void remove(int id) {
		tracks.removeIf(track -> track.id == id);
		confirmed = confirmed.stream().filter(track -> track.id() != id).toList();
	}

	@Override
	public void reset() {
		tracks.clear();
		pending.clear();
		pendingKeys.clear();
		confirmed = List.of();
		closedThrough = previousTime;
		previousPose = null;
	}

	private class Track {

		private final int id = nextID++;
		private final DetectedObjectType type;
		private int hits = 1;
		private double lastSeen;
		private Translation2d position;
		private Translation2d velocity = Translation2d.kZero;
		private List<DetectionKey> evidence;

		private Track(Group group) {
			type = group.best().observation().type();
			position = group.best().position();
			lastSeen = group.best().time();
			evidence = group.evidence();
		}

		private boolean expired(double time) {
			return time >= lastSeen + config.expirationSeconds();
		}

		private Translation2d predict(double time) {
			return position.plus(velocity.times(time - lastSeen));
		}

		private double distance(Group group) {
			Measurement measurement = group.best();
			double dt = measurement.time() - lastSeen;
			double maximumDistance = config.associationDistanceMeters() + config.maximumSpeedMetersPerSecond() * dt;
			if (
				!type.equals(measurement.observation().type())
					|| dt <= 0
					|| expired(measurement.time())
					|| !ToleranceMath.isNear(position, measurement.position(), maximumDistance)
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
			velocity = velocity.plus(residual.times(config.beta() / (time - lastSeen)));
			if (velocity.getNorm() > config.maximumSpeedMetersPerSecond()) {
				velocity = velocity.times(config.maximumSpeedMetersPerSecond() / velocity.getNorm());
			}
			lastSeen = time;
			evidence = group.evidence();
			hits++;
		}

		private TrackedObject snapshot(Pose2d pose, double nowSeconds) {
			var relative = FieldMath.getRelativeTranslation(pose, predict(nowSeconds));
			var robotVelocity = velocity.rotateBy(pose.getRotation().unaryMinus());
			return new TrackedObject(id, type, relative, robotVelocity, lastSeen, hits, evidence);
		}

	}

}
