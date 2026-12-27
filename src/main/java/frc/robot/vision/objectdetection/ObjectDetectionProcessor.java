package frc.robot.vision.objectdetection;

import edu.wpi.first.math.geometry.Pose3d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig.Mode;
import frc.robot.vision.objectdetection.filters.DetectionRejectionReason;
import frc.robot.vision.objectdetection.observations.DetectionKey;
import frc.robot.vision.objectdetection.observations.ObjectBearing;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.OptionalDouble;

public class ObjectDetectionProcessor {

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

	private final ObjectDetectionConfig config;

	public ObjectDetectionProcessor(ObjectDetectionConfig config) {
		this.config = config;
	}

	public Result processFrame(ObjectDetectionFrame frame) {
		var bearings = new ArrayList<ObjectBearing>(frame.detections().size());
		var rejections = new EnumMap<DetectionRejectionReason, Integer>(DetectionRejectionReason.class);
		var malformed = frame.malformedIndices();
		if (!malformed.isEmpty()) {
			rejections.put(DetectionRejectionReason.MALFORMED_DETECTION, malformed.size());
		}
		int skipped = 0;
		for (int i = 0; i < frame.detections().size(); i++) {
			while (skipped < malformed.size() && malformed.get(skipped) == i + skipped) {
				skipped++;
			}
			var raw = frame.detections().get(i);
			var rejection = config.filters().checkRaw(raw, config.model());
			if (rejection.isPresent()) {
				rejections.merge(rejection.get(), 1, Integer::sum);
				continue;
			}
			var key = new DetectionKey(frame.source(), frame.session(), frame.frameID(), i + skipped);
			var type = config.model().classMapping().get(raw.classID());
			bearings.add(new ObjectBearing(key, type, frame.captureTimeSeconds(), raw));
		}

		if (config.mode() == Mode.CLUSTER) {
			return new Result(List.of(), List.of(), bearings, rejections);
		}
		if (bearings.isEmpty()) {
			return new Result(List.of(), List.of(), List.of(), rejections);
		}
		var camera = config.mountAt().apply(frame.captureTimeSeconds());
		if (camera.isEmpty()) {
			rejections.put(DetectionRejectionReason.MISSING_MOUNT, bearings.size());
			return new Result(List.of(), bearings, List.of(), rejections);
		}
		var observations = new ArrayList<DetectedObjectObservation>(bearings.size());
		for (ObjectBearing bearing : bearings) {
			project(camera.get(), bearing, observations).ifPresent(reason -> rejections.merge(reason, 1, Integer::sum));
		}
		return new Result(observations, bearings, List.of(), rejections);
	}

	private Optional<DetectionRejectionReason> project(Pose3d camera, ObjectBearing bearing, List<DetectedObjectObservation> observations) {
		var raw = bearing.detection();
		var position = config.calculator().calculate(camera, bearing.type(), raw);
		if (position.isEmpty()) {
			return Optional.of(DetectionRejectionReason.INVALID_GEOMETRY);
		}
		OptionalDouble error = config.uncertainty()
			.map(model -> model.estimate(config.calculator(), camera, bearing.type(), raw))
			.orElseGet(OptionalDouble::empty);
		var rejection = config.filters().checkPosition(camera, bearing, position.get(), error);
		if (rejection.isEmpty()) {
			observations.add(
				new DetectedObjectObservation(
					bearing.type(),
					position.get(),
					bearing.timestampSeconds(),
					bearing.key(),
					raw.confidence(),
					raw.areaPercentage(),
					raw.boundingBox(),
					error
				)
			);
		}
		return rejection;
	}

}
