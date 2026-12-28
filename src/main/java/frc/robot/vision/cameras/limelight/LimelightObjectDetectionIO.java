package frc.robot.vision.cameras.limelight;

import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.GenericSubscriber;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.TimestampedString;
import edu.wpi.first.wpilibj.Timer;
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
	private LimelightDetectorFrame pendingExposure;
	private long blockedThroughMicros;
	private long session;
	private long bootAfterMicros = -1;
	private long lastWrongPipelineMicros = -1;
	private LimelightDetectorFrame lastFrame;
	private LimelightDetectorFrame restartCandidate;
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
		var mismatch = pipelineMismatch(micros, now, cameraAlive);
		if (mismatch != null) {
			inputs.connected = true;
			pendingExposure = null;
			accept(inputs, mismatch, loopSeconds);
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
			inputs.connected = cameraAlive;
			inputs.status = cameraAlive ? InputStatus.NO_DATA : InputStatus.NO_UPDATE;
			streamInterrupted = true;
			pendingExposure = null;
			restartCandidate = null;
			return;
		}
		inputs.connected = true;
		// A newer publication supersedes the pending one unless its capture belongs to the next loop.
		LimelightDetectorFrame ready = null;
		if (pendingExposure != null && pendingExposure.captureSeconds() <= loopSeconds) {
			ready = pendingExposure;
			pendingExposure = null;
		}
		if (lastPublication == null || micros != lastPublication.timestamp || !Objects.equals(sample.value, lastPublication.value)) {
			lastPublication = sample;
			pendingExposure = null;
			if (micros <= 0 || !Double.isFinite(now) || published > now + MAX_PUBLICATION_SKEW_SECONDS) {
				inputs.status = InputStatus.MALFORMED;
				return;
			}
			var latest = LimelightDetectorFrame.decode(sample.value, profile, micros, limits);
			if (latest.status() == InputStatus.FRAME && latest.captureSeconds() > loopSeconds) {
				pendingExposure = latest;
			} else {
				ready = latest;
			}
		}
		if (ready != null) {
			accept(inputs, ready, loopSeconds);
		}
	}

	private boolean isFresh(long micros, double now) {
		double time = Conversions.microSecondsToSeconds(micros);
		return micros > 0 && time <= now + MAX_PUBLICATION_SKEW_SECONDS && now < time + profile.connectionTimeoutSeconds();
	}

	/** A different pipeline can stop publishing JSON entirely. Never override a newer detector publication with cached metadata. */
	private LimelightDetectorFrame pipelineMismatch(long jsonMicros, double now, boolean cameraAlive) {
		if (activePipeline == null || limits == null || !activePipeline.exists()) {
			return null;
		}
		var pipeline = activePipeline.get();
		// getpipe can be an integer or a double, depending on the publisher.
		if (!(pipeline.getValue() instanceof Number index) || index.doubleValue() != index.intValue()) {
			return null;
		}
		int active = index.intValue();
		long micros = pipeline.getTime();
		if (active == limits.expectedPipelineIndex() || active < 0 || active > 9) {
			return null;
		}
		if (micros <= jsonMicros || micros < lastWrongPipelineMicros || lastFrame != null && micros <= lastFrame.publishMicros()) {
			return null;
		}
		// The active index may be unchanged for the entire match. Only the heartbeat advances every frame.
		if (Conversions.microSecondsToSeconds(micros) > now + MAX_PUBLICATION_SKEW_SECONDS || !cameraAlive && !isFresh(micros, now)) {
			return null;
		}
		return new LimelightDetectorFrame(InputStatus.WRONG_PIPELINE, micros, active, -1);
	}

	private void accept(ObjectDetectionInputs inputs, LimelightDetectorFrame decoded, double loopSeconds) {
		long micros = decoded.publishMicros();
		double capture = decoded.captureSeconds();
		inputs.pipelineIndex = decoded.pipelineIndex();
		inputs.frameID = decoded.frameID();
		inputs.publishMicros = micros;
		inputs.status = decoded.status();
		if (decoded.status() != InputStatus.FRAME) {
			if (
				decoded.status() == InputStatus.WRONG_PIPELINE
					&& micros >= lastWrongPipelineMicros
					&& (lastFrame == null || micros > lastFrame.publishMicros())
			) {
				lastWrongPipelineMicros = micros;
				restartCandidate = null;
			}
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

	private boolean updateSession(LimelightDetectorFrame next, double loopSeconds) {
		if (next.publishMicros() <= lastWrongPipelineMicros || bootAfterMicros >= 0 && !next.bootedAfter(bootAfterMicros)) {
			return false;
		}
		if (lastFrame != null && next.publishMicros() <= lastFrame.publishMicros()) {
			return next.publishMicros() == lastFrame.publishMicros() && next.frameID() == lastFrame.frameID();
		}
		boolean clockReset = lastFrame != null && next.couldBeClockResetAfter(lastFrame);
		boolean counterReset = lastFrame != null && next.counterResetAfter(lastFrame);
		if (limits != null && limits.isExpired(next.captureSeconds(), loopSeconds)) {
			// A late first frame can corroborate a restart, but cannot advance the accepted frame or session.
			if (clockReset || counterReset) {
				restartCandidate = next;
			}
			return true;
		}
		boolean switched = lastFrame != null
			&& (lastFrame.publishMicros() < lastWrongPipelineMicros || lastFrame.pipelineIndex() != next.pipelineIndex());
		// A pipeline switch alone can reset the counter, but must still advance the camera clock.
		boolean restart = clockReset || counterReset && !switched;
		if (switched && !restart && next.cameraUptimeMicros() <= lastFrame.cameraUptimeMicros()) {
			return false;
		}
		if (restart || switched) {
			// Confirm a live restart with two advancing exposures to rule out delayed packets.
			if (restart && !streamInterrupted && (restartCandidate == null || !next.follows(restartCandidate))) {
				restartCandidate = next;
				return false;
			}
			if (clockReset) {
				bootAfterMicros = lastFrame.publishMicros();
			}
			session++;
		} else if (lastFrame != null && !next.follows(lastFrame)) {
			// Let the manager report duplicates without refreshing the age of the original exposure.
			return next.frameID() == lastFrame.frameID() && next.captureSeconds() >= lastFrame.captureSeconds();
		}
		lastFrame = next;
		restartCandidate = null;
		streamInterrupted = false;
		return true;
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
