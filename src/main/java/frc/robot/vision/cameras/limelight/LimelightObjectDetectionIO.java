package frc.robot.vision.cameras.limelight;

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

/** Read-only connection to a dedicated Limelight. Hailo inference and pipeline selection stay on the camera. */
public class LimelightObjectDetectionIO implements ObjectDetectionIO, AutoCloseable {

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

		/** Previous top-left convention, for cameras already calibrated with these units. */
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
	private TimestampedString handled;
	private DecodeResult deferred;
	private long blockedThroughMicros;
	private long session;
	private long bootAfterMicros = -1;
	private long lastWrongModeMicros = -1;
	private DecodeResult previous;
	private DecodeResult restartCandidate;
	private boolean disconnected;

	public LimelightObjectDetectionIO(String name, Profile profile) {
		this.name = ObjectDetectionIO.validateName(name);
		this.profile = Objects.requireNonNull(profile);
		liveClock = Timer::getFPGATimestamp;
		subscriber = LimelightHelpers.getLimelightNTTable(name)
			.getStringTopic("json")
			.subscribe("", PubSubOption.periodic(TimeUtil.DEFAULT_CYCLE_TIME_SECONDS));
	}

	LimelightObjectDetectionIO(String name, Profile profile, DoubleSupplier liveClock, StringSubscriber subscriber) {
		this.name = ObjectDetectionIO.validateName(name);
		this.profile = Objects.requireNonNull(profile);
		this.liveClock = liveClock;
		this.subscriber = subscriber;
	}

	@Override
	public String getName() {
		return name;
	}

	@Override
	public void updateInputs(ObjectDetectionInputs inputs, double loopSeconds) {
		inputs.session = session;
		TimestampedString sample = subscriber.getAtomic();
		// AdvantageKit freezes the loop clock before this read. A publication may be newer than the loop while capture is older.
		double now = liveClock.getAsDouble();
		long micros = sample.timestamp;
		double published = Conversions.microSecondsToSeconds(micros);
		boolean startup = micros == 0 && (sample.value == null || sample.value.isEmpty());
		if (
			!subscriber.exists()
				|| startup
				|| micros > 0 && (micros <= blockedThroughMicros || now >= published + profile.connectionTimeoutSeconds())
		) {
			if (published <= now) {
				blockedThroughMicros = Math.max(blockedThroughMicros, micros);
			}
			disconnected = true;
			deferred = null;
			restartCandidate = null;
			return;
		}
		inputs.connected = true;
		// Prefer the newest eligible exposure. Keep at most one newer exposure for the next loop.
		DecodeResult ready = null;
		if (deferred != null && deferred.captureSeconds() <= loopSeconds) {
			ready = deferred;
			deferred = null;
		}
		if (handled == null || micros != handled.timestamp || !Objects.equals(sample.value, handled.value)) {
			handled = sample;
			deferred = null;
			if (micros <= 0 || !Double.isFinite(now) || published > now) {
				inputs.status = InputStatus.MALFORMED;
				return;
			}
			var latest = LimelightDetectorJsonDecoder.decode(sample.value, profile, micros);
			if (latest.status() == InputStatus.FRAME && latest.captureSeconds() > loopSeconds) {
				deferred = latest;
			} else {
				ready = latest;
			}
		}
		if (ready != null) {
			accept(inputs, ready);
		}
	}

	private void accept(ObjectDetectionInputs inputs, DecodeResult decoded) {
		long micros = decoded.publishMicros();
		double capture = decoded.captureSeconds();
		inputs.pipelineIndex = decoded.pipelineIndex();
		inputs.frameID = decoded.frameID();
		inputs.publishMicros = micros;
		inputs.status = decoded.status();
		if (decoded.status() == InputStatus.WRONG_PIPELINE) {
			lastWrongModeMicros = Math.max(lastWrongModeMicros, micros);
		}
		if (decoded.status() != InputStatus.FRAME) {
			return;
		}
		if (capture < 0) {
			inputs.status = InputStatus.MALFORMED;
			return;
		}
		if (!updateSession(decoded)) {
			inputs.status = InputStatus.OUT_OF_ORDER;
			return;
		}
		inputs.session = session;
		inputs.captureTimeSeconds = capture;
		inputs.latencySeconds = decoded.latencySeconds();
		inputs.timestampOrigin = TimestampOrigin.PUBLICATION_MINUS_LATENCY;
		inputs.setDetections(decoded.detections(), decoded.malformedIndices());
	}

	private boolean updateSession(DecodeResult next) {
		if (next.publishMicros() <= lastWrongModeMicros || bootAfterMicros >= 0 && !next.bootedAfter(bootAfterMicros)) {
			return false;
		}
		if (previous != null && next.publishMicros() <= previous.publishMicros()) {
			return next.publishMicros() == previous.publishMicros() && next.frameID() == previous.frameID();
		}
		// Pipeline switches can restart the counter without rebooting the camera.
		if (previous != null && (previous.publishMicros() < lastWrongModeMicros || previous.pipelineIndex() != next.pipelineIndex())) {
			session++;
		} else if (previous != null && !next.follows(previous)) {
			// A republished old exposure may have a larger frame ID than the new pipeline.
			if (!next.couldBeRestartAfter(previous)) {
				return next.frameID() == previous.frameID();
			}
			// Require two advancing frames to confirm a restart on a live connection.
			if (!disconnected && (restartCandidate == null || !next.follows(restartCandidate))) {
				restartCandidate = next;
				return false;
			}
			bootAfterMicros = previous.publishMicros();
			session++;
		}
		previous = next;
		restartCandidate = null;
		disconnected = false;
		return true;
	}

	@Override
	public void close() {
		subscriber.close();
	}

}
