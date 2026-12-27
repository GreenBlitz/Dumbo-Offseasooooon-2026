package frc.robot.vision.objectdetection;

import frc.robot.vision.objectdetection.ObjectDetectionManager.Source;
import frc.robot.vision.objectdetection.ObjectDetectionManager.SourceStatus;
import frc.robot.vision.objectdetection.ObjectDetectionProcessor.Result;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO.InputStatus;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionInputsAutoLogged;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame;
import frc.utils.Conversions;
import org.littletonrobotics.junction.Logger;

import java.util.Objects;
import java.util.Optional;

/** One source's frame ordering, freshness and last accepted snapshot. */
final class ObjectDetectionCamera {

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

	ObjectDetectionCamera(String name, Source source) {
		this.name = name;
		this.logPath = "ObjectDetection/Cameras/" + name;
		this.source = source;
	}

	Result getResult() {
		return result;
	}

	SourceStatus getStatus() {
		return status;
	}

	Optional<ObjectDetectionFrame> getLatestFrame() {
		return Optional.ofNullable(latestFrame);
	}

	private void poll(double nowSeconds) {
		inputs.beginPoll();
		try {
			source.io().updateInputs(inputs, nowSeconds);
		} catch (RuntimeException exception) {
			inputs.status = InputStatus.IO_ERROR;
			Logger.recordOutput(logPath + "/LastIOError", exception.toString());
		}
		int limit = source.limits().maximumDetections();
		inputs.validateForLogging(limit);
		Logger.processInputs(logPath + "/Inputs", inputs);
		// Replay replaces the input arrays, so apply the same bounds to the restored payload.
		if (Logger.hasReplaySource()) {
			inputs.validateForLogging(limit);
		}
	}

	/** Report whether the manager needs to rebuild its combined snapshot. */
	boolean update(double nowSeconds) {
		Result previous = result;
		poll(nowSeconds);
		status = checkStatus(nowSeconds);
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
			ObjectDetectionLog.recordResult(logPath, result, droppedFrames);
		}
		return previous != result;
	}

	private SourceStatus checkStatus(double nowSeconds) {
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
		return switch (inputs.status) {
			case NO_UPDATE -> SourceStatus.NO_UPDATE;
			case WRONG_PIPELINE -> wrongPipeline();
			case OVERFLOW -> SourceStatus.OVERFLOW;
			case MALFORMED -> SourceStatus.MALFORMED;
			case IO_ERROR -> SourceStatus.IO_ERROR;
			case FRAME -> inputs.pipelineIndex == source.limits().expectedPipelineIndex() ? checkFrame(nowSeconds) : wrongPipeline();
		};
	}

	// A different pipeline may restart the frame counter. Compare robot-clock publications instead.
	private SourceStatus wrongPipeline() {
		if (inputs.publishMicros < 0) {
			return SourceStatus.MALFORMED;
		}
		if (inputs.publishMicros <= lastPublishMicros) {
			return SourceStatus.OUT_OF_ORDER;
		}
		lastPublishMicros = inputs.publishMicros;
		return SourceStatus.WRONG_PIPELINE;
	}

	private SourceStatus checkFrame(double nowSeconds) {
		if (inputs.frameID < 0 || inputs.publishMicros < 0) {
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
		if (!inputs.hasValidTime(nowSeconds)) {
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

	private boolean isExpired(double captureTimeSeconds, double nowSeconds) {
		return nowSeconds >= captureTimeSeconds + source.limits().maximumAgeSeconds();
	}

	private void clearSnapshot() {
		latestFrame = null;
		result = Result.EMPTY;
	}

}
