package frc.robot.vision.objectdetection;

import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.objectdetection.ObjectDetectionProcessor.Result;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig;
import frc.robot.vision.objectdetection.filters.DetectionRejectionReason;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO.InputStatus;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionInputsAutoLogged;
import frc.robot.vision.objectdetection.interfaces.ObjectTracker;
import frc.robot.vision.objectdetection.observations.ObjectBearing;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame;
import frc.robot.vision.objectdetection.observations.TrackedObject;
import frc.utils.Conversions;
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

	private final Map<String, SourceState> sources;
	private final DoubleSupplier clock;
	private final Optional<ObjectTracker> tracker;
	private List<DetectedObjectObservation> observations;

	public ObjectDetectionManager(List<Source> sources) {
		this(sources, TimeUtil::getCurrentTimeSeconds);
	}

	public ObjectDetectionManager(List<Source> sources, DoubleSupplier clock) {
		this(sources, clock, Optional.empty());
	}

	public ObjectDetectionManager(List<Source> sources, DoubleSupplier clock, Optional<ObjectTracker> tracker) {
		this.tracker = Objects.requireNonNull(tracker);
		this.clock = Objects.requireNonNull(clock);
		this.sources = new LinkedHashMap<>();
		this.observations = List.of();
		for (Source source : sources) {
			String name = source.io().getName();
			if (name == null || name.isBlank() || name.contains("/") || this.sources.containsKey(name)) {
				throw new IllegalArgumentException("Invalid or duplicate object detection source name: " + name);
			}
			this.sources.put(name, new SourceState(name, source));
		}
	}

	public void update() {
		if (sources.isEmpty() && tracker.isEmpty()) {
			return;
		}
		long start = System.nanoTime();
		double nowSeconds = clock.getAsDouble();
		for (SourceState source : sources.values()) {
			source.update(nowSeconds);
		}
		observations = sources.values().stream().flatMap(source -> source.result.observations().stream()).toList();
		tracker.ifPresent(active -> {
			var fresh = sources.values()
				.stream()
				.filter(source -> source.status == SourceStatus.NEW_FRAME)
				.flatMap(source -> source.result.observations().stream())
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
		return sources.values().stream().flatMap(source -> source.result.bearings().stream()).toList();
	}

	@Override
	public List<ObjectBearing> getClusters() {
		return sources.values().stream().flatMap(source -> source.result.clusters().stream()).toList();
	}

	public Map<DetectionRejectionReason, Integer> getRejections(String sourceName) {
		return getSource(sourceName).result.rejections();
	}

	public Optional<ObjectDetectionFrame> getLatestFrame(String sourceName) {
		return Optional.ofNullable(getSource(sourceName).latestFrame);
	}

	public SourceStatus getSourceStatus(String sourceName) {
		return getSource(sourceName).status;
	}

	private SourceState getSource(String name) {
		SourceState source = sources.get(name);
		if (source == null) {
			throw new IllegalArgumentException("Unknown object detection source: " + name);
		}
		return source;
	}

	private static class SourceState {

		private final String name;
		private final String logPath;
		private final Source source;
		private final ObjectDetectionInputsAutoLogged inputs;

		private long droppedFrames;
		private long session = -1;
		private long lastFrameID = -1;
		private long lastPublishMicros = -1;
		private double lastCaptureTimeSeconds = Double.NEGATIVE_INFINITY;
		private SourceStatus status = SourceStatus.NO_UPDATE;
		private ObjectDetectionFrame latestFrame;
		private Result result = Result.EMPTY;

		private SourceState(String name, Source source) {
			this.name = name;
			this.logPath = "ObjectDetection/Cameras/" + name;
			this.source = source;
			this.inputs = new ObjectDetectionInputsAutoLogged();
		}

		private void update(double nowSeconds) {
			Result previous = result;
			inputs.beginPoll();
			try {
				source.io().updateInputs(inputs, nowSeconds);
			} catch (RuntimeException exception) {
				inputs.status = InputStatus.IO_ERROR;
				Logger.recordOutput(logPath + "/LastIOError", exception.toString());
			}
			inputs.validateForLogging(source.limits().maximumDetections());
			Logger.processInputs(logPath + "/Inputs", inputs);

			status = checkFrame(nowSeconds);
			switch (status) {
				case NEW_FRAME, EMPTY_FRAME -> acceptFrame();
				case DISCONNECTED, IO_ERROR, PROCESSING_ERROR, MALFORMED, WRONG_PIPELINE, OVERFLOW -> clearSnapshot();
				case DUPLICATE, OUT_OF_ORDER, NO_UPDATE, STALE -> {
					// These events do not replace or refresh the last accepted measurement.
				}
			}
			if (latestFrame != null && isExpired(latestFrame.captureTimeSeconds(), nowSeconds)) {
				clearSnapshot();
				status = SourceStatus.STALE;
			}
			Logger.recordOutput(logPath + "/Status", status);
			Logger.recordOutput(logPath + "/AgeSeconds", latestFrame == null ? Double.NaN : nowSeconds - latestFrame.captureTimeSeconds());
			if (previous != result || status == SourceStatus.EMPTY_FRAME) {
				ObjectDetectionLog.recordObservations(logPath + "/Observations", result.observations());
				Logger.recordOutput(logPath + "/Accepted", result.observations().size());
				Logger.recordOutput(logPath + "/Clusters", result.clusters().size());
				Logger.recordOutput(logPath + "/DroppedFrames", droppedFrames);
				for (DetectionRejectionReason reason : DetectionRejectionReason.values()) {
					Logger.recordOutput(logPath + "/Rejected/" + reason, result.rejections().getOrDefault(reason, 0));
				}
			}
		}

		private SourceStatus checkFrame(double nowSeconds) {
			if (inputs.status == InputStatus.IO_ERROR) {
				return SourceStatus.IO_ERROR;
			}
			if (!inputs.connected) {
				// On reconnect, require a publication newer than any already seen while disconnected.
				if (inputs.status == InputStatus.FRAME && Conversions.microSecondsToSeconds(inputs.publishMicros) <= nowSeconds) {
					lastPublishMicros = Math.max(lastPublishMicros, inputs.publishMicros);
				}
				return SourceStatus.DISCONNECTED;
			}
			if (inputs.session < 0) {
				return SourceStatus.MALFORMED;
			}
			if (inputs.session < session) {
				return SourceStatus.OUT_OF_ORDER;
			}
			if (inputs.session > session) {
				// Frame IDs restart with the camera. Robot-clock publication times do not.
				clearSnapshot();
				session = inputs.session;
				lastFrameID = -1;
			}
			if (inputs.status == InputStatus.NO_UPDATE) {
				return SourceStatus.NO_UPDATE;
			}
			if (
				inputs.status == InputStatus.WRONG_PIPELINE
					|| inputs.status == InputStatus.FRAME && inputs.pipelineIndex != source.limits().expectedPipelineIndex()
			) {
				// A different pipeline may restart the frame counter. Compare robot-clock publications instead.
				if (inputs.publishMicros < 0) {
					return SourceStatus.MALFORMED;
				}
				if (inputs.publishMicros <= lastPublishMicros) {
					return SourceStatus.OUT_OF_ORDER;
				}
				lastPublishMicros = inputs.publishMicros;
				return SourceStatus.WRONG_PIPELINE;
			}
			if (inputs.status == InputStatus.OVERFLOW) {
				return SourceStatus.OVERFLOW;
			}
			if (inputs.status != InputStatus.FRAME || inputs.frameID < 0 || inputs.publishMicros < 0) {
				return SourceStatus.MALFORMED;
			}
			if (inputs.frameID < lastFrameID || inputs.publishMicros < lastPublishMicros) {
				return SourceStatus.OUT_OF_ORDER;
			}
			if (inputs.frameID == lastFrameID) {
				return SourceStatus.DUPLICATE;
			}
			if (inputs.publishMicros == lastPublishMicros) {
				return SourceStatus.OUT_OF_ORDER;
			}
			if (inputs.exceedsLimit(source.limits().maximumDetections())) {
				return SourceStatus.OVERFLOW;
			}
			if (!inputs.hasValidLayout() || !hasValidTime(nowSeconds)) {
				return SourceStatus.MALFORMED;
			}
			if (inputs.captureTimeSeconds < lastCaptureTimeSeconds) {
				return SourceStatus.OUT_OF_ORDER;
			}
			if (isExpired(inputs.captureTimeSeconds, nowSeconds)) {
				return SourceStatus.STALE;
			}
			return inputs.classIDs.length == 0 ? SourceStatus.EMPTY_FRAME : SourceStatus.NEW_FRAME;
		}

		private void acceptFrame() {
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
				return;
			}
			try {
				result = Objects.requireNonNull(source.processFrame().apply(latestFrame));
			} catch (RuntimeException exception) {
				clearSnapshot();
				status = SourceStatus.PROCESSING_ERROR;
				Logger.recordOutput(logPath + "/LastProcessingError", exception.toString());
			}
		}

		private boolean hasValidTime(double nowSeconds) {
			return inputs.timestampOrigin != null
				&& inputs.timestampOrigin != TimestampOrigin.UNKNOWN
				&& Double.isFinite(inputs.captureTimeSeconds)
				&& inputs.captureTimeSeconds >= 0
				&& inputs.captureTimeSeconds <= nowSeconds
				&& Double.isFinite(inputs.latencySeconds)
				&& inputs.latencySeconds >= 0;
		}

		private boolean isExpired(double captureTimeSeconds, double nowSeconds) {
			return nowSeconds >= captureTimeSeconds + source.limits().maximumAgeSeconds();
		}

		private void clearSnapshot() {
			latestFrame = null;
			result = Result.EMPTY;
		}

	}

}
