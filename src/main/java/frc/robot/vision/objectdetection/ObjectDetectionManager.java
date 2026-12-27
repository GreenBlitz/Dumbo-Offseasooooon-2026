package frc.robot.vision.objectdetection;

import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.objectdetection.ObjectDetectionProcessor.Result;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig;
import frc.robot.vision.objectdetection.filters.DetectionRejectionReason;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO;
import frc.robot.vision.objectdetection.interfaces.ObjectTracker;
import frc.robot.vision.objectdetection.observations.ObjectBearing;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame;
import frc.robot.vision.objectdetection.observations.TrackedObject;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Function;

public class ObjectDetectionManager implements ObjectDetector.Managed {

	/** A camera and its independent acceptance limits. The processor runs once per accepted, nonempty frame. */
	public record Source(ObjectDetectionIO io, Limits limits, Function<ObjectDetectionFrame, Result> processFrame) {

		public Source(ObjectDetectionIO io, ObjectDetectionConfig config) {
			this(io, config.limits(), new ObjectDetectionProcessor(config)::processFrame);
		}

		public Source(
			ObjectDetectionIO io,
			int pipeline,
			double maximumAgeSeconds,
			int maximumDetections,
			Function<ObjectDetectionFrame, List<DetectedObjectObservation>> processor
		) {
			this(
				io,
				new Limits(pipeline, maximumAgeSeconds, maximumDetections),
				frame -> new Result(processor.apply(frame), List.of(), List.of(), Map.of())
			);
			Objects.requireNonNull(processor);
		}

		public Source {
			Objects.requireNonNull(io);
			Objects.requireNonNull(limits);
			Objects.requireNonNull(processFrame);
		}

	}

	public enum SourceStatus {
		NO_UPDATE,
		NEW_FRAME,
		EMPTY_FRAME,
		DUPLICATE,
		OUT_OF_ORDER,
		STALE,
		DISCONNECTED,
		IO_ERROR,
		PROCESSING_ERROR,
		MALFORMED,
		WRONG_PIPELINE,
		OVERFLOW
	}

	private final Map<String, ObjectDetectionCamera> cameras = new LinkedHashMap<>();
	private final DoubleSupplier clock;
	private final Optional<ObjectTracker> tracker;
	private List<DetectedObjectObservation> observations = List.of();

	public ObjectDetectionManager(List<Source> sources) {
		this(sources, TimeUtil::getCurrentTimeSeconds);
	}

	public ObjectDetectionManager(List<Source> sources, DoubleSupplier clock) {
		this(sources, clock, Optional.empty());
	}

	public ObjectDetectionManager(List<Source> sources, DoubleSupplier clock, Optional<ObjectTracker> tracker) {
		this.tracker = Objects.requireNonNull(tracker);
		this.clock = Objects.requireNonNull(clock);
		for (Source source : sources) {
			String name = ObjectDetectionIO.validateName(source.io().getName());
			if (cameras.putIfAbsent(name, new ObjectDetectionCamera(name, source)) != null) {
				throw new IllegalArgumentException("Duplicate object detection source name " + name);
			}
		}
	}

	public void update() {
		if (cameras.isEmpty() && tracker.isEmpty()) {
			return;
		}
		long start = System.nanoTime();
		double nowSeconds = clock.getAsDouble();
		boolean changed = false;
		for (ObjectDetectionCamera camera : cameras.values()) {
			changed |= camera.update(nowSeconds);
		}
		if (changed) {
			observations = cameras.values().stream().flatMap(camera -> camera.getResult().observations().stream()).toList();
		}
		tracker.ifPresent(active -> {
			var fresh = cameras.values()
				.stream()
				.filter(camera -> camera.getStatus() == SourceStatus.NEW_FRAME)
				.flatMap(camera -> camera.getResult().observations().stream())
				.toList();
			try {
				active.update(nowSeconds, fresh);
			} catch (RuntimeException exception) {
				active.reset();
				Logger.recordOutput("ObjectDetection/Tracking/Error", exception.toString());
			}
		});
		Logger.recordOutput("ObjectDetection/UpdateMilliseconds", (System.nanoTime() - start) / 1e6);
	}

	@Override
	public List<DetectedObjectObservation> getRobotRelativeObjectTranslations() {
		return observations;
	}

	@Override
	public List<TrackedObject> getTrackedObjects() {
		return tracker.map(ObjectTracker::getTrackedObjects).orElseGet(List::of);
	}

	public void resetTracking() {
		tracker.ifPresent(ObjectTracker::reset);
	}

	public void removeTrack(int id) {
		tracker.ifPresent(active -> active.remove(id));
	}

	@Override
	public List<ObjectBearing> getBearings() {
		return cameras.values().stream().flatMap(camera -> camera.getResult().bearings().stream()).toList();
	}

	@Override
	public List<ObjectBearing> getClusters() {
		return cameras.values().stream().flatMap(camera -> camera.getResult().clusters().stream()).toList();
	}

	public Map<DetectionRejectionReason, Integer> getRejections(String sourceName) {
		return getCamera(sourceName).getResult().rejections();
	}

	public Optional<ObjectDetectionFrame> getLatestFrame(String sourceName) {
		return getCamera(sourceName).getLatestFrame();
	}

	public SourceStatus getSourceStatus(String sourceName) {
		return getCamera(sourceName).getStatus();
	}

	private ObjectDetectionCamera getCamera(String name) {
		ObjectDetectionCamera camera = cameras.get(name);
		if (camera == null) {
			throw new IllegalArgumentException("Unknown object detection source: " + name);
		}
		return camera;
	}

}
