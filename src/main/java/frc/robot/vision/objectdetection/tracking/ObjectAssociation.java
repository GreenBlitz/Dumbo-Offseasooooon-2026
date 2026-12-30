package frc.robot.vision.objectdetection.tracking;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.DetectionKey;
import frc.utils.math.FieldMath;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

final class ObjectAssociation {

	record Measurement(DetectedObjectObservation observation, Pose2d capturePose, Translation2d position) {

		Measurement(DetectedObjectObservation observation, Pose2d capturePose) {
			this(
				observation,
				capturePose,
				FieldMath.getTranslationRelativeToZero(capturePose, observation.robotRelativeObjectTranslation().toTranslation2d())
			);
		}

		double time() {
			return observation.timestampSeconds();
		}

		String source() {
			return observation.key().source();
		}

	}

	static final Comparator<DetectionKey> EXPOSURE_ORDER = Comparator.comparingLong(DetectionKey::session)
		.thenComparingLong(DetectionKey::frameID);

	static final Comparator<DetectedObjectObservation> OBSERVATION_ORDER = Comparator
		.comparingDouble(DetectedObjectObservation::timestampSeconds)
		.thenComparing(o -> o.key().source())
		.thenComparing(DetectedObjectObservation::key, EXPOSURE_ORDER.reversed())
		.thenComparingInt(o -> o.key().detectionIndex());

	private static final Comparator<Measurement> PREFERENCE = Comparator
		.comparingDouble((Measurement measurement) -> measurement.observation.positionErrorMeters().orElse(Double.POSITIVE_INFINITY))
		.thenComparing(Comparator.comparingDouble(Measurement::time).reversed())
		.thenComparing(Measurement::source);

	record Group(Measurement best, List<DetectionKey> evidence) {}

	private ObjectAssociation() {}

	/** Consume one camera at a time. Two detections in one image can never merge with each other. */
	static List<Group> group(Iterable<List<Measurement>> frames, double distanceMeters) {
		var groups = new ArrayList<Group>();
		for (var measurements : frames) {
			int[] matches = MinimumCostAssignment.match(groups, measurements, (group, measurement) -> {
				if (!group.best.observation.type().equals(measurement.observation.type())) {
					return Double.POSITIVE_INFINITY;
				}
				double distance = group.best.position.getDistance(measurement.position);
				return distance <= distanceMeters ? distance : Double.POSITIVE_INFINITY;
			});
			for (int i = 0; i < measurements.size(); i++) {
				var measurement = measurements.get(i);
				var key = measurement.observation.key();
				if (matches[i] < 0) {
					groups.add(new Group(measurement, List.of(key)));
				} else {
					Group group = groups.get(matches[i]);
					var evidence = new ArrayList<>(group.evidence);
					evidence.add(key);
					var best = PREFERENCE.compare(measurement, group.best) < 0 ? measurement : group.best;
					groups.set(matches[i], new Group(best, List.copyOf(evidence)));
				}
			}
		}
		return groups;
	}

}
