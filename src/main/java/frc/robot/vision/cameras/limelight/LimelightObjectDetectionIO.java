package frc.robot.vision.cameras.limelight;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.TimestampedString;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.vision.cameras.limelight.LimelightDetectorJsonDecoder.DecodeResult;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
import frc.utils.Conversions;
import frc.utils.time.TimeUtil;

import java.util.Objects;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Read-only connection to a dedicated Limelight. Hailo inference and pipeline selection stay on the camera. */
public class LimelightObjectDetectionIO implements ObjectDetectionIO, AutoCloseable {

	public record Profile(
		String expectedPipelineType,
		int imageWidthPixels,
		int imageHeightPixels,
		int maxPayloadCharacters,
		int maxDetections,
		double connectionTimeoutSeconds
	) {

		public Profile {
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

	private record FrameStamp(long publishMicros, long uptimeMicros, long id, double captureSeconds) {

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
	private long blockedThroughMicros;
	private long session;
	private long bootAfterMicros = -1;
	private FrameStamp previous;
	private FrameStamp restartCandidate;
	private boolean disconnected;

	public LimelightObjectDetectionIO(String name, Profile profile) {
		this(NetworkTableInstance.getDefault(), name, profile, Timer::getFPGATimestamp);
	}

	LimelightObjectDetectionIO(NetworkTableInstance nt, String name, Profile profile, DoubleSupplier liveClock) {
		this.name = validateName(name);
		this.profile = Objects.requireNonNull(profile);
		this.liveClock = liveClock;
		var subscriber = nt.getTable(name).getStringTopic("json").subscribe("", PubSubOption.periodic(TimeUtil.DEFAULT_CYCLE_TIME_SECONDS));
		read = () -> {
			TimestampedString sample = subscriber.getAtomic();
			return new TransportSample(sample.value, sample.timestamp, subscriber.exists());
		};
		close = subscriber::close;
	}

	LimelightObjectDetectionIO(String name, Profile profile, DoubleSupplier liveClock, Supplier<TransportSample> read, Runnable close) {
		this.name = validateName(name);
		this.profile = Objects.requireNonNull(profile);
		this.liveClock = liveClock;
		this.read = read;
		this.close = close;
	}

	private static String validateName(String name) {
		if (name == null || name.isBlank() || name.contains("/")) {
			throw new IllegalArgumentException("Invalid Limelight name " + name);
		}
		return name;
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
			restartCandidate = null;
			return;
		}
		inputs.connected = true;
		if (sample.equals(handled)) {
			return;
		}
		if (micros <= 0 || !Double.isFinite(now) || published > now) {
			handled = sample;
			inputs.status = InputStatus.MALFORMED;
			return;
		}

		DecodeResult decoded = LimelightDetectorJsonDecoder.decode(sample.payload(), profile);
		double capture = published - decoded.latencySeconds();
		if (decoded.status() == InputStatus.FRAME && capture > loopSeconds) {
			// Leave this sample eligible next cycle. Do not give it an artificial capture time.
			return;
		}
		handled = sample;
		inputs.pipelineIndex = decoded.pipelineIndex();
		inputs.frameID = decoded.frameID();
		inputs.publishMicros = micros;
		inputs.status = decoded.status();
		if (decoded.status() != InputStatus.FRAME) {
			return;
		}
		if (capture < 0) {
			inputs.status = InputStatus.MALFORMED;
			return;
		}
		inputs.session = sessionFor(new FrameStamp(micros, decoded.cameraUptimeMicros(), decoded.frameID(), capture));
		inputs.captureTimeSeconds = capture;
		inputs.latencySeconds = decoded.latencySeconds();
		inputs.timestampOrigin = TimestampOrigin.PUBLICATION_MINUS_LATENCY;
		inputs.setDetections(decoded.detections());
	}

	private long sessionFor(FrameStamp next) {
		if (bootAfterMicros >= 0 && !next.bootedAfter(bootAfterMicros)) {
			return session - 1;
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
