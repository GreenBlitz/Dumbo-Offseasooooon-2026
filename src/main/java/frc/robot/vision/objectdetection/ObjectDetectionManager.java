package frc.robot.vision.objectdetection;

import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO.InputStatus;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionInputsAutoLogged;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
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

public class ObjectDetectionManager implements ObjectDetector {

	/** A camera and its independent acceptance limits. The processor runs once per accepted, nonempty frame. */
	public record Source(
		ObjectDetectionIO io,
		int expectedPipelineIndex,
		double maximumAgeSeconds,
		int maximumDetections,
		Function<ObjectDetectionFrame, List<DetectedObjectObservation>> processFrame
	) {

		public Source {
			Objects.requireNonNull(io);
			Objects.requireNonNull(processFrame);
			if (expectedPipelineIndex < 0 || !Double.isFinite(maximumAgeSeconds) || maximumAgeSeconds <= 0 || maximumDetections <= 0) {
				throw new IllegalArgumentException("Invalid object detection limits for " + io.getName());
			}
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
	private List<DetectedObjectObservation> observations;

	public ObjectDetectionManager(List<Source> sources) {
		this(sources, TimeUtil::getCurrentTimeSeconds);
	}

	public ObjectDetectionManager(List<Source> sources, DoubleSupplier clock) {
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
		double nowSeconds = clock.getAsDouble();
		for (SourceState source : sources.values()) {
			source.update(nowSeconds);
		}
		observations = sources.values().stream().flatMap(source -> source.observations.stream()).toList();
	}

	@Override
	public List<DetectedObjectObservation> getRobotRelativeObjectTranslations() {
		return observations;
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

		private long session = -1;
		private long lastFrameID = -1;
		private long lastPublishMicros = -1;
		private double lastCaptureTimeSeconds = Double.NEGATIVE_INFINITY;
		private SourceStatus status = SourceStatus.NO_UPDATE;
		private ObjectDetectionFrame latestFrame;
		private List<DetectedObjectObservation> observations = List.of();

		private SourceState(String name, Source source) {
			this.name = name;
			this.logPath = "ObjectDetection/Cameras/" + name;
			this.source = source;
			this.inputs = new ObjectDetectionInputsAutoLogged();
		}

		private void update(double nowSeconds) {
			inputs.beginPoll();
			try {
				source.io().updateInputs(inputs, nowSeconds);
			} catch (RuntimeException exception) {
				inputs.status = InputStatus.IO_ERROR;
				Logger.recordOutput(logPath + "/LastIOError", exception.toString());
			}
			inputs.validateForLogging(source.maximumDetections());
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
			if (inputs.status == InputStatus.WRONG_PIPELINE) {
				return inputs.publishMicros < lastPublishMicros || inputs.frameID < lastFrameID
					? SourceStatus.OUT_OF_ORDER
					: SourceStatus.WRONG_PIPELINE;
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
			if (inputs.pipelineIndex != source.expectedPipelineIndex()) {
				return SourceStatus.WRONG_PIPELINE;
			}
			if (inputs.frameID == lastFrameID) {
				return SourceStatus.DUPLICATE;
			}
			if (inputs.publishMicros == lastPublishMicros) {
				return SourceStatus.OUT_OF_ORDER;
			}
			if (inputs.classIDs.length > source.maximumDetections()) {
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
			lastFrameID = inputs.frameID;
			lastPublishMicros = inputs.publishMicros;
			lastCaptureTimeSeconds = inputs.captureTimeSeconds;
			latestFrame = inputs.toFrame(name);
			if (latestFrame.detections().isEmpty()) {
				observations = List.of();
				return;
			}
			try {
				observations = List.copyOf(source.processFrame().apply(latestFrame));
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
			return nowSeconds >= captureTimeSeconds + source.maximumAgeSeconds();
		}

		private void clearSnapshot() {
			latestFrame = null;
			observations = List.of();
		}

	}

}
