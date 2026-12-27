package frc.robot.vision.cameras.limelight;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.TimestampedString;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.vision.cameras.limelight.LimelightDetectorJsonDecoder.DecodeResult;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
import frc.utils.Conversions;
import frc.utils.limelight.LimelightHelpers;
import frc.utils.time.TimeUtil;

import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.Supplier;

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

	/** Select from a known capture at the configured output resolution. Never infer units from one target. */
	public record ImageConvention(CornerOrigin corners, VerticalAngle verticalAngle, AreaUnit area) {

		public ImageConvention {
			Objects.requireNonNull(corners);
			Objects.requireNonNull(verticalAngle);
			Objects.requireNonNull(area);
		}

	}

	public record Profile(
		String expectedPipelineType,
		int imageWidthPixels,
		int imageHeightPixels,
		int maxPayloadCharacters,
		int maxDetections,
		double connectionTimeoutSeconds,
		ImageConvention convention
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
				new ImageConvention(CornerOrigin.TOP_LEFT, VerticalAngle.POSITIVE_DOWN, AreaUnit.FRACTION)
			);
		}

		/** Use the template's neural pipeline and share the payload limit with the processor. */
		public Limits limits(double maximumAgeSeconds) {
			return new Limits(LimelightPipeline.NEURAL_DETECTION.getPipelineIndex(), maximumAgeSeconds, maxDetections);
		}

		public Profile {
			Objects.requireNonNull(convention);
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

	record TransportSample(String payload, long publishMicros, boolean publisherPresent) {}

	private record Publication(long micros, DecodeResult frame) {

		double captureSeconds() {
			return Conversions.microSecondsToSeconds(micros) - frame.latencySeconds();
		}

	}

	private record FrameStamp(long publishMicros, long uptimeMicros, long id, double captureSeconds, int pipelineIndex) {

		boolean follows(FrameStamp previous) {
			return publishMicros > previous.publishMicros
				&& uptimeMicros > previous.uptimeMicros
				&& id > previous.id
				&& captureSeconds >= previous.captureSeconds;
		}

		// Allow timing jitter across the independent camera and robot clocks.
		boolean bootedAfter(long previousPublishMicros) {
			return uptimeMicros - 1_000_000L <= publishMicros - previousPublishMicros;
		}

	}

	private final String name;
	private final Profile profile;
	private final DoubleSupplier liveClock;
	private final Supplier<TransportSample> read;
	private final Runnable close;
	private TransportSample handled;
	private Publication deferred;
	private long blockedThroughMicros;
	private long session;
	private long bootAfterMicros = -1;
	private long lastWrongModeMicros = -1;
	private FrameStamp previous;
	private FrameStamp restartCandidate;
	private boolean disconnected;

	public LimelightObjectDetectionIO(String name, Profile profile) {
		this(LimelightHelpers::getLimelightNTTable, name, profile, Timer::getFPGATimestamp);
	}

	LimelightObjectDetectionIO(NetworkTableInstance nt, String name, Profile profile, DoubleSupplier liveClock) {
		this(nt::getTable, name, profile, liveClock);
	}

	private LimelightObjectDetectionIO(Function<String, NetworkTable> table, String name, Profile profile, DoubleSupplier liveClock) {
		this.name = ObjectDetectionIO.validateName(name);
		this.profile = Objects.requireNonNull(profile);
		this.liveClock = liveClock;
		var subscriber = table.apply(name).getStringTopic("json").subscribe("", PubSubOption.periodic(TimeUtil.DEFAULT_CYCLE_TIME_SECONDS));
		read = () -> {
			TimestampedString sample = subscriber.getAtomic();
			return new TransportSample(sample.value, sample.timestamp, subscriber.exists());
		};
		close = subscriber::close;
	}

	LimelightObjectDetectionIO(String name, Profile profile, DoubleSupplier liveClock, Supplier<TransportSample> read, Runnable close) {
		this.name = ObjectDetectionIO.validateName(name);
		this.profile = Objects.requireNonNull(profile);
		this.liveClock = liveClock;
		this.read = read;
		this.close = close;
	}

	@Override
	public String getName() {
		return name;
	}

	@Override
	public void updateInputs(ObjectDetectionInputs inputs) {
		updateInputs(inputs, Double.POSITIVE_INFINITY);
	}

	@Override
	public void updateInputs(ObjectDetectionInputs inputs, double loopSeconds) {
		inputs.beginPoll();
		inputs.session = session;
		TransportSample sample = read.get();
		// AdvantageKit freezes the loop clock before this read. A publication may be newer than the loop while capture is older.
		double now = liveClock.getAsDouble();
		long micros = sample.publishMicros();
		double published = Conversions.microSecondsToSeconds(micros);
		boolean startup = micros == 0 && (sample.payload() == null || sample.payload().isEmpty());
		if (
			!sample.publisherPresent()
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
		// Keep one decoded exposure when the camera is consistently ahead of the loop clock.
		// A newer eligible publication supersedes it. Disconnects and invalid packets clear it.
		Publication ready = deferred;
		if (!sample.equals(handled)) {
			handled = sample;
			deferred = null;
			if (micros <= 0 || !Double.isFinite(now) || published > now) {
				inputs.status = InputStatus.MALFORMED;
				return;
			}
			var latest = new Publication(micros, LimelightDetectorJsonDecoder.decode(sample.payload(), profile));
			if (latest.frame().status() == InputStatus.FRAME && latest.captureSeconds() > loopSeconds) {
				deferred = latest;
			} else {
				ready = latest;
			}
		} else if (ready != null && ready.captureSeconds() <= loopSeconds) {
			deferred = null;
		}
		if (ready == null || ready.frame().status() == InputStatus.FRAME && ready.captureSeconds() > loopSeconds) {
			return;
		}
		accept(inputs, ready);
	}

	private void accept(ObjectDetectionInputs inputs, Publication publication) {
		long micros = publication.micros();
		double capture = publication.captureSeconds();
		var decoded = publication.frame();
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
		inputs.session = sessionFor(new FrameStamp(micros, decoded.cameraUptimeMicros(), decoded.frameID(), capture, decoded.pipelineIndex()));
		inputs.captureTimeSeconds = capture;
		inputs.latencySeconds = decoded.latencySeconds();
		inputs.timestampOrigin = TimestampOrigin.PUBLICATION_MINUS_LATENCY;
		inputs.setDetections(decoded.detections(), decoded.malformedIndices());
	}

	private long sessionFor(FrameStamp next) {
		if (bootAfterMicros >= 0 && !next.bootedAfter(bootAfterMicros)) {
			return session - 1;
		}
		// Pipelines can have independent frame counters even while camera uptime keeps advancing.
		if (next.publishMicros <= lastWrongModeMicros) {
			return session;
		}
		if (
			previous != null
				&& next.publishMicros > previous.publishMicros
				&& (previous.publishMicros < lastWrongModeMicros || previous.pipelineIndex != next.pipelineIndex)
		) {
			previous = null;
			session++;
		}
		if (previous != null && !next.follows(previous)) {
			if (
				next.publishMicros <= previous.publishMicros
					|| next.captureSeconds < previous.captureSeconds
					|| next.uptimeMicros >= previous.uptimeMicros
					|| next.id > previous.id
					|| !next.bootedAfter(previous.publishMicros)
			) {
				return session;
			}
			// A single reordered packet cannot establish a restart on a live connection.
			if (!disconnected && (restartCandidate == null || !next.follows(restartCandidate))) {
				restartCandidate = next;
				return session;
			}
			bootAfterMicros = previous.publishMicros;
			session++;
		}
		previous = next;
		restartCandidate = null;
		disconnected = false;
		return session;
	}

	@Override
	public void close() {
		close.run();
	}

}
