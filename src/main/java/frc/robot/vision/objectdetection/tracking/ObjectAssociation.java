package frc.robot.vision.objectdetection.tracking;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.objectdetection.observations.DetectionKey;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.TreeMap;
import java.util.function.ToDoubleBiFunction;

final class ObjectAssociation {

	record Measurement(DetectedObjectObservation observation, Translation2d position) {

		double time() {
			return observation.timestampSeconds();
		}

		String source() {
			return observation.key().source();
		}

	}

	static final Comparator<DetectedObjectObservation> OBSERVATION_ORDER = Comparator
		.comparingDouble(DetectedObjectObservation::timestampSeconds)
		.thenComparing(o -> o.key().source())
		.thenComparingInt(o -> o.key().detectionIndex());

	static final Comparator<Measurement> CAPTURE_ORDER = Comparator.comparing(Measurement::observation, OBSERVATION_ORDER);

	private static final Comparator<Measurement> PREFERENCE = Comparator
		.comparingDouble((Measurement measurement) -> measurement.observation.positionErrorMeters().orElse(Double.POSITIVE_INFINITY))
		.thenComparing(Comparator.comparingDouble(Measurement::time).reversed())
		.thenComparing(Measurement::source);

	record Group(Measurement best, List<DetectionKey> evidence) {}

	private record Pair(int left, int right, double distance) {}

	private ObjectAssociation() {}

	/** Consume one camera at a time. Two detections in one image can never merge with each other. */
	static List<Group> group(List<Measurement> batch, double distanceMeters) {
		var cameras = new TreeMap<String, List<Measurement>>();
		for (Measurement measurement : batch) {
			cameras.computeIfAbsent(measurement.source(), name -> new ArrayList<>()).add(measurement);
		}
		var groups = new ArrayList<Group>();
		for (var measurements : cameras.values()) {
			int[] matches = match(groups, measurements, (group, measurement) -> {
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

	/** Greedy nearest-neighbor matching. Caller supplies stable order and returns infinity for an ineligible pair. */
	static <L, R> int[] match(List<L> left, List<R> right, ToDoubleBiFunction<L, R> distance) {
		var pairs = new ArrayList<Pair>();
		for (int i = 0; i < left.size(); i++) {
			for (int j = 0; j < right.size(); j++) {
				double value = distance.applyAsDouble(left.get(i), right.get(j));
				if (Double.isFinite(value)) {
					pairs.add(new Pair(i, j, value));
				}
			}
		}
		pairs.sort(Comparator.comparingDouble(Pair::distance).thenComparingInt(Pair::left).thenComparingInt(Pair::right));
		boolean[] taken = new boolean[left.size()];
		int[] matches = new int[right.size()];
		Arrays.fill(matches, -1);
		for (Pair pair : pairs) {
			if (!taken[pair.left] && matches[pair.right] < 0) {
				matches[pair.right] = pair.left;
				taken[pair.left] = true;
			}
		}
		return matches;
	}

}
