package frc.robot.vision.objectdetection;

import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.ObjectDetectionConfig.Mode;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.OptionalDouble;

import static frc.robot.vision.objectdetection.DetectionRejectionReason.*;

/** One exposure, identified by source, session and frameID. Capture time uses the robot clock. */
public record ObjectDetectionFrame(
	String source,
	long session,
	long frameID,
	int pipelineIndex,
	double captureTimeSeconds,
	TimestampOrigin timestampOrigin,
	List<RawObjectDetection> detections,
	List<Integer> malformedIndices
) {

	public enum TimestampOrigin {
		UNKNOWN,
		CAPTURE,
		PUBLICATION_MINUS_LATENCY
	}

	public ObjectDetectionFrame {
		detections = List.copyOf(detections);
		malformedIndices = List.copyOf(malformedIndices);
	}

	/** Index in the original camera frame, before any individual rejection. */
	public record DetectionKey(String source, long session, long frameID, int detectionIndex) {}

	/** Typed camera-relative measurement. A usable bearing does not imply that depth is known. */
	public record ObjectBearing(DetectionKey key, DetectedObjectType type, double timestampSeconds, RawObjectDetection detection) {}

	public record Result(
		List<DetectedObjectObservation> observations,
		List<ObjectBearing> bearings,
		List<ObjectBearing> clusters,
		Map<DetectionRejectionReason, Integer> rejections
	) {

		static final Result EMPTY = new Result(List.of(), List.of(), List.of(), Map.of());

		public Result {
			observations = List.copyOf(observations);
			bearings = List.copyOf(bearings);
			clusters = List.copyOf(clusters);
			rejections = Map.copyOf(rejections);
		}

	}

	/** Apply the camera's season configuration exactly once to this exposure. */
	public Result process(ObjectDetectionConfig config) {
		var rejections = new EnumMap<DetectionRejectionReason, Integer>(DetectionRejectionReason.class);
		var bearings = classify(config, rejections);
		if (bearings.isEmpty() || config.mode() == Mode.CLUSTER) {
			return new Result(List.of(), List.of(), bearings, rejections);
		}
		var mount = config.mountAt().apply(captureTimeSeconds);
		if (mount.isEmpty()) {
			rejections.put(MISSING_MOUNT, bearings.size());
			return new Result(List.of(), bearings, List.of(), rejections);
		}
		var camera = mount.get();
		var observations = new ArrayList<DetectedObjectObservation>(bearings.size());
		for (var bearing : bearings) {
			var raw = bearing.detection();
			var type = bearing.type();
			var position = config.calculator().calculate(camera, type, raw);
			if (position.isEmpty()) {
				rejections.merge(INVALID_GEOMETRY, 1, Integer::sum);
				continue;
			}
			var error = config.uncertainty()
				.map(model -> model.estimate(config.calculator(), camera, type, raw))
				.orElseGet(OptionalDouble::empty);
			var rejection = config.filters().checkPosition(camera, bearing, position.get(), error);
			if (rejection.isPresent()) {
				rejections.merge(rejection.get(), 1, Integer::sum);
				continue;
			}
			observations.add(
				new DetectedObjectObservation(
					type,
					position.get(),
					captureTimeSeconds,
					bearing.key(),
					raw.confidence(),
					raw.areaPercentage(),
					raw.boundingBox(),
					error
				)
			);
		}
		return new Result(observations, bearings, List.of(), rejections);
	}

	private List<ObjectBearing> classify(ObjectDetectionConfig config, Map<DetectionRejectionReason, Integer> rejections) {
		var bearings = new ArrayList<ObjectBearing>(detections.size());
		if (!malformedIndices.isEmpty()) {
			rejections.put(MALFORMED_DETECTION, malformedIndices.size());
		}
		int skipped = 0;
		for (int i = 0; i < detections.size(); i++) {
			while (skipped < malformedIndices.size() && malformedIndices.get(skipped) == i + skipped) {
				skipped++;
			}
			var raw = detections.get(i);
			var type = config.model().classMapping().get(raw.classID());
			var rejection = config.filters().checkRaw(raw, type, config.model());
			if (rejection.isPresent()) {
				rejections.merge(rejection.get(), 1, Integer::sum);
				continue;
			}
			var key = new DetectionKey(source, session, frameID, i + skipped);
			bearings.add(new ObjectBearing(key, type, captureTimeSeconds, raw));
		}
		return bearings;
	}

}
