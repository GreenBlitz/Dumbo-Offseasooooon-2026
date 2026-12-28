package frc.robot.vision.cameras.limelight;

import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.GenericSubscriber;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.TimestampedString;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.vision.cameras.limelight.LimelightDetectorJsonDecoder.DecodeResult;
import frc.robot.vision.objectdetection.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.ObjectDetectionConfig;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.TimestampOrigin;
import frc.robot.vision.objectdetection.ObjectDetectionIO;
import frc.utils.Conversions;
import frc.utils.limelight.LimelightHelpers;
import frc.utils.time.TimeUtil;

import java.util.Objects;
import java.util.function.DoubleSupplier;

/** Read-only connection to a dedicated Limelight. Enable JSON in the detector pipeline's Output tab. */
public class LimelightObjectDetectionIO implements ObjectDetectionIO, AutoCloseable {

	private static final double MAX_PUBLICATION_SKEW_SECONDS = 0.015;

	public enum CornerOrigin {
		TOP_LEFT,
		CENTER_RIGHT_DOWN,
		CENTER_RIGHT_UP
	}

	public enum VerticalAngle {
		POSITIVE_UP,
		POSITIVE_DOWN
	}

	public enum AreaUnit {
		FRACTION,
		PERCENT
	}

	/** Use the output resolution and angle, corner and area conventions measured on this camera. */
	public record Profile(
		String expectedPipelineType,
		int imageWidthPixels,
		int imageHeightPixels,
		int maxPayloadCharacters,
		int maxDetections,
		double connectionTimeoutSeconds,
		CornerOrigin corners,
		VerticalAngle verticalAngle,
		AreaUnit area
	) {

		/** @deprecated Assumes top-left corners, positive-down pitch and fractional area. Specify the measured conventions explicitly. */
		@Deprecated
		public Profile(String pipeline, int width, int height, int maxCharacters, int maxDetections, double timeoutSeconds) {
			this(
				pipeline,
				width,
				height,
				maxCharacters,
				maxDetections,
				timeoutSeconds,
				CornerOrigin.TOP_LEFT,
				VerticalAngle.POSITIVE_DOWN,
				AreaUnit.FRACTION
			);
		}

		/** Use the template's neural pipeline and share the payload limit with the processor. */
		public Limits limits(double maximumAgeSeconds) {
			return new Limits(LimelightPipeline.NEURAL_DETECTION.getPipelineIndex(), maximumAgeSeconds, maxDetections);
		}

		public LimelightObjectDetectionIO open(String name, ObjectDetectionConfig config) {
			if (maxDetections != config.limits().maximumDetections()) {
				throw new IllegalArgumentException("Limelight and processing detection limits disagree");
			}
			config.validateResolution(imageWidthPixels, imageHeightPixels);
			return new LimelightObjectDetectionIO(name, this);
		}

		public Profile {
			Objects.requireNonNull(corners);
			Objects.requireNonNull(verticalAngle);
			Objects.requireNonNull(area);
			if (
				expectedPipelineType == null
					|| expectedPipelineType.isBlank()
					|| imageWidthPixels <= 0
					|| imageHeightPixels <= 0
					|| maxPayloadCharacters <= 0
					|| maxDetections <= 0
					|| !Double.isFinite(connectionTimeoutSeconds)
					|| connectionTimeoutSeconds <= 0
			) {
				throw new IllegalArgumentException("Invalid Limelight object detection profile");
			}
		}

	}

	private final String name;
	private final Profile profile;
	private final DoubleSupplier liveClock;
	private final StringSubscriber subscriber;
	private final DoubleSubscriber heartbeat;
	private final GenericSubscriber activePipeline;
	private Limits limits;
	private TimestampedString lastPublication;
	private DecodeResult pendingExposure;
	private long blockedThroughMicros;
	private long session;
	private long bootAfterMicros = -1;
	private long lastWrongPipelineMicros = -1;
	private DecodeResult lastDetectorFrame;
	private DecodeResult restartCandidate;
	private boolean streamInterrupted;

	public LimelightObjectDetectionIO(String name, Profile profile) {
		this.name = ObjectDetectionIO.validateName(name);
		this.profile = Objects.requireNonNull(profile);
		liveClock = Timer::getFPGATimestamp;
		var table = LimelightHelpers.getLimelightNTTable(name);
		var period = PubSubOption.periodic(TimeUtil.DEFAULT_CYCLE_TIME_SECONDS);
		subscriber = table.getStringTopic("json").subscribe("", period);
		heartbeat = table.getDoubleTopic("hb").subscribe(0, period);
		activePipeline = table.getTopic("getpipe").genericSubscribe(period);
	}

	LimelightObjectDetectionIO(String name, Profile profile, DoubleSupplier liveClock, StringSubscriber subscriber) {
		this.name = ObjectDetectionIO.validateName(name);
		this.profile = Objects.requireNonNull(profile);
		this.liveClock = liveClock;
		this.subscriber = subscriber;
		heartbeat = null;
		activePipeline = null;
	}

	@Override
	public String getName() {
		return name;
	}

	@Override
	public void setLimits(Limits limits) {
		this.limits = Objects.requireNonNull(limits);
	}

	@Override
	public void updateInputs(ObjectDetectionInputs inputs, double loopSeconds) {
		inputs.session = session;
		TimestampedString sample = subscriber.getAtomic();
		// AdvantageKit freezes the loop clock before this read. A publication may be newer than the loop while capture is older.
		double now = liveClock.getAsDouble();
		long micros = sample.timestamp;
		double published = Conversions.microSecondsToSeconds(micros);
		boolean cameraAlive = heartbeat != null && heartbeat.exists() && isFresh(heartbeat.getLastChange(), now);
		if (reportPipelineMismatch(inputs, micros, now, cameraAlive)) {
			return;
		}
		boolean startup = micros == 0 && (sample.value == null || sample.value.isEmpty());
		if (
			!subscriber.exists()
				|| startup
				|| micros > 0 && (micros <= blockedThroughMicros || now >= published + profile.connectionTimeoutSeconds())
		) {
			if (published <= now + MAX_PUBLICATION_SKEW_SECONDS) {
				blockedThroughMicros = Math.max(blockedThroughMicros, micros);
			}
			if (cameraAlive) {
				inputs.connected = true;
				inputs.status = InputStatus.NO_DATA;
			}
			streamInterrupted = true;
			pendingExposure = null;
			restartCandidate = null;
			return;
		}
		inputs.connected = true;
		// Prefer the newest eligible exposure. Keep at most one newer exposure for the next loop.
		DecodeResult currentExposure = null;
		if (pendingExposure != null && pendingExposure.captureSeconds() <= loopSeconds) {
			currentExposure = pendingExposure;
			pendingExposure = null;
		}
		if (lastPublication == null || micros != lastPublication.timestamp || !Objects.equals(sample.value, lastPublication.value)) {
			lastPublication = sample;
			pendingExposure = null;
			if (micros <= 0 || !Double.isFinite(now) || published > now + MAX_PUBLICATION_SKEW_SECONDS) {
				inputs.status = InputStatus.MALFORMED;
				return;
			}
			var latest = LimelightDetectorJsonDecoder.decode(sample.value, profile, micros, limits);
			if (latest.status() == InputStatus.FRAME && latest.captureSeconds() > loopSeconds) {
				pendingExposure = latest;
			} else {
				currentExposure = latest;
			}
		}
		if (currentExposure != null) {
			accept(inputs, currentExposure, loopSeconds);
		}
	}

	private boolean isFresh(long micros, double now) {
		double time = Conversions.microSecondsToSeconds(micros);
		return micros > 0 && time <= now + MAX_PUBLICATION_SKEW_SECONDS && now < time + profile.connectionTimeoutSeconds();
	}

	/** A different pipeline can stop publishing JSON entirely. Never override a newer detector publication with cached metadata. */
	private boolean reportPipelineMismatch(ObjectDetectionInputs inputs, long jsonMicros, double now, boolean cameraAlive) {
		if (activePipeline == null || limits == null || !activePipeline.exists()) {
			return false;
		}
		var pipeline = activePipeline.get();
		// getpipe can be an integer or a double, depending on the publisher.
		if (!(pipeline.getValue() instanceof Number index) || index.doubleValue() != index.intValue()) {
			return false;
		}
		int active = index.intValue();
		if (active == limits.expectedPipelineIndex() || active < 0 || active > 9) {
			return false;
		}
		long micros = pipeline.getTime();
		if (
			micros <= jsonMicros || micros < lastWrongPipelineMicros || lastDetectorFrame != null && micros <= lastDetectorFrame.publishMicros()
		) {
			return false;
		}
		// The active index may be unchanged for the entire match. Only the heartbeat advances every frame.
		if (Conversions.microSecondsToSeconds(micros) > now + MAX_PUBLICATION_SKEW_SECONDS || !cameraAlive && !isFresh(micros, now)) {
			return false;
		}
		inputs.connected = true;
		inputs.pipelineIndex = active;
		inputs.publishMicros = micros;
		inputs.status = InputStatus.WRONG_PIPELINE;
		lastWrongPipelineMicros = micros;
		restartCandidate = null;
		pendingExposure = null;
		return true;
	}

	private void accept(ObjectDetectionInputs inputs, DecodeResult decoded, double loopSeconds) {
		long micros = decoded.publishMicros();
		double capture = decoded.captureSeconds();
		inputs.pipelineIndex = decoded.pipelineIndex();
		inputs.frameID = decoded.frameID();
		inputs.publishMicros = micros;
		inputs.status = decoded.status();
		if (
			decoded.status() == InputStatus.WRONG_PIPELINE
				&& micros > lastWrongPipelineMicros
				&& (lastDetectorFrame == null || micros > lastDetectorFrame.publishMicros())
		) {
			lastWrongPipelineMicros = micros;
			restartCandidate = null;
		}
		if (decoded.status() != InputStatus.FRAME) {
			return;
		}
		if (capture < 0) {
			inputs.status = InputStatus.MALFORMED;
			return;
		}
		// The manager reports stale frames, but they cannot establish a new detector session.
		if (!updateSession(decoded, loopSeconds)) {
			inputs.status = InputStatus.OUT_OF_ORDER;
			return;
		}
		inputs.session = session;
		inputs.captureTimeSeconds = capture;
		inputs.latencySeconds = decoded.latencySeconds();
		inputs.timestampOrigin = TimestampOrigin.PUBLICATION_MINUS_LATENCY;
		inputs.setDetections(decoded.detections(), decoded.malformedIndices());
	}

	private boolean updateSession(DecodeResult next, double loopSeconds) {
		if (next.publishMicros() <= lastWrongPipelineMicros || bootAfterMicros >= 0 && !next.bootedAfter(bootAfterMicros)) {
			return false;
		}
		if (lastDetectorFrame != null && next.publishMicros() <= lastDetectorFrame.publishMicros()) {
			return next.publishMicros() == lastDetectorFrame.publishMicros() && next.frameID() == lastDetectorFrame.frameID();
		}
		boolean clockReset = lastDetectorFrame != null && next.couldBeClockResetAfter(lastDetectorFrame);
		boolean counterReset = lastDetectorFrame != null && next.counterResetAfter(lastDetectorFrame);
		if (limits != null && limits.isExpired(next.captureSeconds(), loopSeconds)) {
			// A late first frame can corroborate a restart, but cannot advance the accepted frame or session.
			if (clockReset || counterReset) {
				restartCandidate = next;
			}
			return true;
		}
		boolean switched = returnedToDetector(next);
		if (clockReset || counterReset && !switched) {
			if (!confirmRestart(next)) {
				return false;
			}
			// Resetting only the frame counter leaves the camera clock running.
			if (clockReset) {
				bootAfterMicros = lastDetectorFrame.publishMicros();
			}
			session++;
		} else if (switched) {
			// A pipeline switch can reset frame IDs. Republishing an old exposure cannot advance camera uptime.
			if (next.cameraUptimeMicros() <= lastDetectorFrame.cameraUptimeMicros()) {
				return false;
			}
			session++;
		} else if (lastDetectorFrame != null && !next.follows(lastDetectorFrame)) {
			// Let the manager report duplicates without refreshing the age of the original exposure.
			return next.frameID() == lastDetectorFrame.frameID() && next.captureSeconds() >= lastDetectorFrame.captureSeconds();
		}
		lastDetectorFrame = next;
		restartCandidate = null;
		streamInterrupted = false;
		return true;
	}

	private boolean returnedToDetector(DecodeResult next) {
		return lastDetectorFrame != null
			&& (lastDetectorFrame.publishMicros() < lastWrongPipelineMicros || lastDetectorFrame.pipelineIndex() != next.pipelineIndex());
	}

	private boolean confirmRestart(DecodeResult next) {
		// A live connection needs two advancing frames to distinguish a reboot from a delayed packet.
		if (streamInterrupted || restartCandidate != null && next.follows(restartCandidate)) {
			return true;
		}
		restartCandidate = next;
		return false;
	}

	@Override
	public void close() {
		subscriber.close();
		if (heartbeat != null) {
			heartbeat.close();
			activePipeline.close();
		}
	}

}
