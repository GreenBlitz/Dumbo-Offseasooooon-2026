package frc.robot.vision.objectdetection;

import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.objectdetection.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.ObjectBearing;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.Result;
import frc.robot.vision.objectdetection.ObjectDetectionIO.InputStatus;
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

public class ObjectDetectionManager implements ObjectDetector {

	/** A camera and its independent acceptance limits. The processor runs once per accepted, nonempty frame. */
	public record Source(ObjectDetectionIO io, Limits limits, Function<ObjectDetectionFrame, Result> processFrame) {

		public Source(ObjectDetectionIO io, ObjectDetectionConfig config) {
			this(io, config.limits(), frame -> frame.process(config));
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

	private final Map<String, Camera> cameras = new LinkedHashMap<>();
	private final DoubleSupplier clock;
	private final Optional<ObjectTracker> tracker;
	private final List<DetectedObjectObservation> fresh = new ArrayList<>();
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
			String name = ObjectDetectionIO.validateName(source.io.getName());
			if (cameras.putIfAbsent(name, new Camera(name, source)) != null) {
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
		fresh.clear();
		for (Camera camera : cameras.values()) {
			changed |= camera.update(nowSeconds);
			if (tracker.isPresent() && camera.status == SourceStatus.NEW_FRAME) {
				fresh.addAll(camera.result.observations());
			}
		}
		if (changed) {
			observations = collect(Result::observations);
		}
		tracker.ifPresent(active -> {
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

	private Camera getCamera(String name) {
		Camera camera = cameras.get(name);
		if (camera == null) {
			throw new IllegalArgumentException("Unknown object detection source: " + name);
		}
		return camera;
	}

	/** One source's frame ordering, freshness and last accepted snapshot. */
	private static final class Camera {

		private final String name;
		private final String logPath;
		private final Source source;
		private final ObjectDetectionInputsAutoLogged inputs = new ObjectDetectionInputsAutoLogged();

		private long droppedFrames;
		private long session = -1;
		private long lastFrameID = -1;
		private long lastPublishMicros = -1;
		private double lastCaptureTimeSeconds = Double.NEGATIVE_INFINITY;
		private SourceStatus status = SourceStatus.NO_UPDATE;
		private ObjectDetectionFrame latestFrame;
		private Result result = Result.EMPTY;

		private Camera(String name, Source source) {
			this.name = name;
			this.logPath = "ObjectDetection/Cameras/" + name;
			this.source = source;
		}

		private boolean update(double nowSeconds) {
			Result previous = result;
			inputs.beginPoll();
			boolean replay = Logger.hasReplaySource();
			if (!replay) {
				try {
					source.io.updateInputs(inputs, nowSeconds);
				} catch (RuntimeException exception) {
					inputs.status = InputStatus.IO_ERROR;
					Logger.recordOutput(logPath + "/LastIOError", exception.toString());
				}
				inputs.validateForLogging(source.limits.maximumDetections());
			}
			Logger.processInputs(logPath + "/Inputs", inputs);
			if (replay) {
				inputs.validateForLogging(source.limits.maximumDetections());
			}

			status = process(nowSeconds);
			// Silence and late packets cannot extend the lifetime of an accepted measurement.
			if (latestFrame != null && expired(latestFrame.captureTimeSeconds(), nowSeconds)) {
				status = clear(SourceStatus.STALE);
			}
			Logger.recordOutput(logPath + "/Status", status);
			Logger.recordOutput(logPath + "/AgeSeconds", latestFrame == null ? Double.NaN : nowSeconds - latestFrame.captureTimeSeconds());
			if (previous != result || status == SourceStatus.EMPTY_FRAME) {
				ObjectDetectionLog.recordResult(logPath, result, droppedFrames);
			}
			return previous != result;
		}

		private SourceStatus process(double nowSeconds) {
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
				clear(SourceStatus.NO_UPDATE);
			}
			return switch (inputs.status) {
				case NO_UPDATE -> SourceStatus.NO_UPDATE;
				case OVERFLOW -> clear(SourceStatus.OVERFLOW);
				case FRAME, WRONG_PIPELINE -> processPublication(nowSeconds);
				default -> clear(SourceStatus.MALFORMED);
			};
		}

		private SourceStatus processPublication(double nowSeconds) {
			if (inputs.publishMicros < 0) {
				return clear(SourceStatus.MALFORMED);
			}
			// Pipeline changes can restart frame IDs. Publication time stays on the robot clock.
			if (inputs.status == InputStatus.WRONG_PIPELINE || inputs.pipelineIndex != source.limits.expectedPipelineIndex()) {
				if (inputs.publishMicros <= lastPublishMicros) {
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
			if (inputs.frameID < lastFrameID || inputs.publishMicros <= lastPublishMicros) {
				return SourceStatus.OUT_OF_ORDER;
			}
			if (!inputs.hasValidTime(nowSeconds)) {
				return clear(SourceStatus.MALFORMED);
			}
			if (inputs.captureTimeSeconds < lastCaptureTimeSeconds) {
				return SourceStatus.OUT_OF_ORDER;
			}
			if (expired(inputs.captureTimeSeconds, nowSeconds)) {
				return SourceStatus.STALE;
			}
			return acceptFrame();
		}

		private SourceStatus acceptFrame() {
			if (lastFrameID >= 0) {
				droppedFrames += inputs.frameID - lastFrameID - 1;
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
				result = Objects.requireNonNull(source.processFrame.apply(latestFrame));
				return SourceStatus.NEW_FRAME;
			} catch (RuntimeException exception) {
				Logger.recordOutput(logPath + "/LastProcessingError", exception.toString());
				return clear(SourceStatus.PROCESSING_ERROR);
			}
		}

		private boolean expired(double captureTimeSeconds, double nowSeconds) {
			return nowSeconds >= captureTimeSeconds + source.limits.maximumAgeSeconds();
		}

		private SourceStatus clear(SourceStatus reason) {
			latestFrame = null;
			result = Result.EMPTY;
			return reason;
		}

	}

}
