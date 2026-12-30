package frc.robot.vision.objectdetection;

import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.objectdetection.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.ObjectBearing;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.Result;
import frc.robot.vision.objectdetection.ObjectDetectionIO.InputStatus;
import frc.robot.vision.objectdetection.ObjectDetectionIO.ObjectDetectionInputs;
import frc.robot.vision.objectdetection.tracking.ObjectTracker;
import frc.robot.vision.objectdetection.tracking.TrackedObject;
import frc.utils.Conversions;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.Supplier;

public class ObjectDetectionManager implements ObjectDetector {

	public enum SourceStatus {
		NO_UPDATE,
		NO_DATA,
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

	private final Map<String, CameraState> cameras = new LinkedHashMap<>();
	private Map<String, DetectedObjectType> types = Map.of();
	private final DoubleSupplier clock;
	private final Optional<ObjectTracker> tracker;
	private final List<DetectedObjectObservation> newObservations = new ArrayList<>();
	private List<DetectedObjectObservation> observations = List.of();

	public ObjectDetectionManager() {
		this(TimeUtil::getCurrentTimeSeconds, Optional.empty());
	}

	public ObjectDetectionManager(DoubleSupplier clock, Optional<ObjectTracker> tracker) {
		this.clock = Objects.requireNonNull(clock);
		this.tracker = Objects.requireNonNull(tracker);
	}

	/** Validate names and shared physical dimensions before opening a device. Failed cameras reserve neither. */
	public void addCamera(String name, ObjectDetectionConfig config, Supplier<ObjectDetectionIO> open) {
		checkName(name);
		var model = config.model();
		var definitions = ObjectModelConfig.mergeTypes(types, model.classMapping().values());
		var io = open.get();
		if (!name.equals(io.getName())) {
			throw new IllegalArgumentException("IO name does not match camera name");
		}
		var camera = registerCamera(io, config.limits(), frame -> frame.process(config));
		types = definitions;
		Logger.recordOutput(camera.logPath + "/Model", model.modelName());
	}

	public void addCamera(ObjectDetectionIO io, ObjectDetectionConfig config) {
		addCamera(io.getName(), config, () -> io);
	}

	public void addCamera(ObjectDetectionIO io, Limits limits, Function<ObjectDetectionFrame, Result> processFrame) {
		checkName(io.getName());
		registerCamera(io, limits, processFrame);
	}

	private CameraState registerCamera(ObjectDetectionIO io, Limits limits, Function<ObjectDetectionFrame, Result> processFrame) {
		io.validateLimits(limits);
		var camera = new CameraState(io, limits, processFrame);
		cameras.put(camera.name, camera);
		return camera;
	}

	private void checkName(String name) {
		if (cameras.containsKey(ObjectDetectionIO.validateName(name))) {
			throw new IllegalArgumentException("Duplicate object detection source name " + name);
		}
	}

	public void update() {
		if (cameras.isEmpty() && tracker.isEmpty()) {
			return;
		}
		long start = System.nanoTime();
		double nowSeconds = clock.getAsDouble();
		boolean changed = false;
		newObservations.clear();
		for (CameraState camera : cameras.values()) {
			changed |= camera.update(nowSeconds);
			if (tracker.isPresent() && camera.status == SourceStatus.NEW_FRAME) {
				newObservations.addAll(camera.result.observations());
			}
		}
		if (changed) {
			observations = collect(Result::observations);
		}
		tracker.ifPresent(active -> {
			try {
				active.update(nowSeconds, newObservations, earliestCameraCapture());
			} catch (RuntimeException exception) {
				active.reset();
				Logger.recordOutput("ObjectDetection/Tracking/Error", exception.toString());
			}
		});
		Logger.recordOutput("ObjectDetection/UpdateMilliseconds", (System.nanoTime() - start) / 1e6);
	}

	/** An empty frame also proves that this camera has finished an earlier capture window. */
	private double earliestCameraCapture() {
		double earliest = Double.POSITIVE_INFINITY;
		for (CameraState camera : cameras.values()) {
			switch (camera.status) {
				case DISCONNECTED, NO_DATA, IO_ERROR, WRONG_PIPELINE -> {
					continue;
				}
				default -> earliest = Math.min(earliest, camera.lastCaptureTimeSeconds);
			}
		}
		return earliest == Double.POSITIVE_INFINITY ? Double.NEGATIVE_INFINITY : earliest;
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
		return collect(Result::bearings);
	}

	@Override
	public List<ObjectBearing> getClusters() {
		return collect(Result::clusters);
	}

	private <T> List<T> collect(Function<Result, List<T>> select) {
		return cameras.values().stream().flatMap(camera -> select.apply(camera.result).stream()).toList();
	}

	public Map<DetectionRejectionReason, Integer> getRejections(String sourceName) {
		return getCamera(sourceName).result.rejections();
	}

	public Optional<ObjectDetectionFrame> getLatestFrame(String sourceName) {
		return Optional.ofNullable(getCamera(sourceName).latestFrame);
	}

	public SourceStatus getSourceStatus(String sourceName) {
		return getCamera(sourceName).status;
	}

	private CameraState getCamera(String name) {
		CameraState camera = cameras.get(name);
		if (camera == null) {
			throw new IllegalArgumentException("Unknown object detection source: " + name);
		}
		return camera;
	}

	/** One source's frame ordering, freshness and last accepted snapshot. */
	private static final class CameraState {

		private final String name;
		private final String logPath;
		private final ObjectDetectionIO io;
		private final Limits limits;
		private final Function<ObjectDetectionFrame, Result> processFrame;

		private long droppedFrames;
		private long session = -1;
		private long lastFrameID = -1;
		private long lastPublishMicros = -1;
		private double lastCaptureTimeSeconds = Double.NEGATIVE_INFINITY;
		private SourceStatus status = SourceStatus.NO_UPDATE;
		private ObjectDetectionFrame latestFrame;
		private Result result = Result.EMPTY;

		private CameraState(ObjectDetectionIO io, Limits limits, Function<ObjectDetectionFrame, Result> processFrame) {
			this.name = io.getName();
			this.logPath = "ObjectDetection/Cameras/" + name;
			this.io = io;
			this.limits = Objects.requireNonNull(limits);
			this.processFrame = Objects.requireNonNull(processFrame);
		}

		private boolean update(double nowSeconds) {
			Result previous = result;
			var inputs = new ObjectDetectionInputs();
			boolean replay = Logger.hasReplaySource();
			if (!replay) {
				try {
					io.updateInputs(inputs, nowSeconds);
				} catch (RuntimeException exception) {
					inputs.status = InputStatus.IO_ERROR;
					Logger.recordOutput(logPath + "/LastIOError", exception.toString());
				}
				inputs.validateForLogging(limits.maximumDetections());
			}
			Logger.processInputs(logPath + "/Inputs", inputs);
			if (replay) {
				inputs.validateForLogging(limits.maximumDetections());
			}
			status = process(inputs, nowSeconds);
			// Silence and late packets cannot extend the lifetime of an accepted measurement.
			if (latestFrame != null && limits.isExpired(latestFrame.captureTimeSeconds(), nowSeconds)) {
				status = clear(SourceStatus.STALE);
			}
			Logger.recordOutput(logPath + "/Status", status);
			Logger.recordOutput(logPath + "/AgeSeconds", latestFrame == null ? Double.NaN : nowSeconds - latestFrame.captureTimeSeconds());
			if (previous != result || status == SourceStatus.EMPTY_FRAME) {
				ObjectDetectionLog.recordResult(logPath, result, droppedFrames);
			}
			return previous != result;
		}

		private SourceStatus process(ObjectDetectionInputs inputs, double nowSeconds) {
			if (inputs.status == InputStatus.IO_ERROR) {
				return clear(SourceStatus.IO_ERROR);
			}
			if (!inputs.connected) {
				// Block cached publications across a disconnect.
				if (inputs.status == InputStatus.FRAME && Conversions.microSecondsToSeconds(inputs.publishMicros) <= nowSeconds) {
					lastPublishMicros = Math.max(lastPublishMicros, inputs.publishMicros);
				}
				return clear(SourceStatus.DISCONNECTED);
			}
			if (inputs.session < 0) {
				return clear(SourceStatus.MALFORMED);
			}
			if (inputs.status == InputStatus.OUT_OF_ORDER || inputs.session < session) {
				return SourceStatus.OUT_OF_ORDER;
			}
			if (inputs.session > session) {
				session = inputs.session;
				lastFrameID = -1;
				lastCaptureTimeSeconds = Double.NEGATIVE_INFINITY;
				clear(SourceStatus.NO_UPDATE);
			}
			return switch (inputs.status) {
				case NO_UPDATE -> SourceStatus.NO_UPDATE;
				case NO_DATA -> clear(SourceStatus.NO_DATA);
				case OVERFLOW -> clear(SourceStatus.OVERFLOW);
				case FRAME, WRONG_PIPELINE -> processPublication(inputs, nowSeconds);
				default -> clear(SourceStatus.MALFORMED);
			};
		}

		private SourceStatus processPublication(ObjectDetectionInputs inputs, double nowSeconds) {
			if (inputs.publishMicros < 0) {
				return clear(SourceStatus.MALFORMED);
			}
			// Pipeline changes can restart frame IDs. Publication time stays on the robot clock.
			if (inputs.status == InputStatus.WRONG_PIPELINE || inputs.pipelineIndex != limits.expectedPipelineIndex()) {
				if (inputs.publishMicros < lastPublishMicros || inputs.publishMicros == lastPublishMicros && latestFrame != null) {
					return SourceStatus.OUT_OF_ORDER;
				}
				lastPublishMicros = inputs.publishMicros;
				return clear(SourceStatus.WRONG_PIPELINE);
			}
			if (inputs.frameID < 0) {
				return clear(SourceStatus.MALFORMED);
			}
			if (inputs.frameID == lastFrameID && inputs.publishMicros >= lastPublishMicros) {
				return SourceStatus.DUPLICATE;
			}
			if (inputs.publishMicros <= lastPublishMicros) {
				return SourceStatus.OUT_OF_ORDER;
			}
			boolean validTime = inputs.hasValidTime(nowSeconds);
			boolean expired = validTime && limits.isExpired(inputs.captureTimeSeconds, nowSeconds);
			if (inputs.hasFrameCounter && inputs.frameID < lastFrameID && !expired) {
				return SourceStatus.OUT_OF_ORDER;
			}
			if (!validTime) {
				return clear(SourceStatus.MALFORMED);
			}
			if (inputs.captureTimeSeconds < lastCaptureTimeSeconds) {
				return SourceStatus.OUT_OF_ORDER;
			}
			return expired ? SourceStatus.STALE : acceptFrame(inputs);
		}

		private SourceStatus acceptFrame(ObjectDetectionInputs inputs) {
			if (!inputs.hasFrameCounter) {
				droppedFrames = -1;
			} else if (lastFrameID >= 0) {
				droppedFrames += inputs.frameID - lastFrameID - 1;
			}
			if (lastFrameID >= 0) {
				double interval = inputs.captureTimeSeconds - lastCaptureTimeSeconds;
				if (interval > 0) {
					Logger.recordOutput(logPath + "/FramesPerSecond", 1 / interval);
				}
			}
			lastFrameID = inputs.frameID;
			lastPublishMicros = inputs.publishMicros;
			lastCaptureTimeSeconds = inputs.captureTimeSeconds;
			latestFrame = inputs.toFrame(name);
			if (latestFrame.detections().isEmpty()) {
				result = Result.EMPTY;
				return SourceStatus.EMPTY_FRAME;
			}
			try {
				result = Objects.requireNonNull(processFrame.apply(latestFrame));
				return SourceStatus.NEW_FRAME;
			} catch (RuntimeException exception) {
				Logger.recordOutput(logPath + "/LastProcessingError", exception.toString());
				return clear(SourceStatus.PROCESSING_ERROR);
			}
		}

		private SourceStatus clear(SourceStatus reason) {
			latestFrame = null;
			result = Result.EMPTY;
			return reason;
		}

	}

}
