package frc.robot.vision.cameras.limelight;

import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.GenericSubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.vision.objectdetection.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.ObjectDetectionConfig;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.TimestampOrigin;
import frc.robot.vision.objectdetection.ObjectDetectionIO;
import frc.utils.Conversions;
import frc.utils.limelight.LimelightHelpers;
import frc.utils.time.TimeUtil;

import java.util.Arrays;
import java.util.Objects;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Read-only NetworkTables adapter for a dedicated neural-detection Limelight using its native binary topics (hb, getpipe, getpipetype, t2d and
 * rawdetections). Does not require JSON output over NetworkTables.
 */
public class LimelightObjectDetectionIO implements ObjectDetectionIO, AutoCloseable {

	public static final int LIMELIGHT_4_WIDTH_PIXELS = 1280;
	public static final int LIMELIGHT_4_HEIGHT_PIXELS = 800;

	private static final double MAX_PUBLICATION_SKEW_SECONDS = 0.015;
	private static final long MAX_POST_RESET_FRAMES_PER_MILLISECOND = 1L;
	private static final long POST_RESET_BURST_TOLERANCE_FRAMES = 1_000L;
	private static final double[] EMPTY_DOUBLES = new double[0];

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

	/** Output resolution and angle, corner and area conventions measured on this camera. */
	public record Profile(
		Optional<String> expectedPipelineType,
		int imageWidthPixels,
		int imageHeightPixels,
		int maxDetections,
		double connectionTimeoutSeconds,
		CornerOrigin corners,
		VerticalAngle verticalAngle,
		AreaUnit area
	) {

		public Profile(
			int imageWidthPixels,
			int imageHeightPixels,
			int maxDetections,
			double connectionTimeoutSeconds,
			CornerOrigin corners,
			VerticalAngle verticalAngle,
			AreaUnit area
		) {
			this(Optional.empty(), imageWidthPixels, imageHeightPixels, maxDetections, connectionTimeoutSeconds, corners, verticalAngle, area);
		}

		/** Standard full-resolution Limelight 4 (1280x800) preset using top-left rawdetections corners, positive-up pitch and percent area. */
		public static Profile limelight4(int maxDetections, double connectionTimeoutSeconds) {
			return limelight4(maxDetections, connectionTimeoutSeconds, CornerOrigin.TOP_LEFT, VerticalAngle.POSITIVE_UP, AreaUnit.PERCENT);
		}

		public static Profile limelight4(
			int maxDetections,
			double connectionTimeoutSeconds,
			CornerOrigin corners,
			VerticalAngle verticalAngle,
			AreaUnit area
		) {
			return new Profile(
				Optional.empty(),
				LIMELIGHT_4_WIDTH_PIXELS,
				LIMELIGHT_4_HEIGHT_PIXELS,
				maxDetections,
				connectionTimeoutSeconds,
				corners,
				verticalAngle,
				area
			);
		}

		/** Use the template's neural pipeline and share the detection count limit with the processor. */
		public Limits limits(double maximumAgeSeconds) {
			return new Limits(LimelightPipeline.NEURAL_DETECTION.getPipelineIndex(), maximumAgeSeconds, maxDetections);
		}

		public void validate(ObjectDetectionConfig config) {
			Objects.requireNonNull(config);
			if (maxDetections != config.limits().maximumDetections()) {
				throw new IllegalArgumentException("Limelight and processing detection limits disagree");
			}
			if (config.model().requireConfidence() || config.model().requireLabel()) {
				throw new IllegalArgumentException(
					"Limelight rawdetections does not publish per-target confidence or labels; set requireConfidence and requireLabel to false"
				);
			}
			config.validateResolution(imageWidthPixels, imageHeightPixels);
		}

		public LimelightObjectDetectionIO open(String name, ObjectDetectionConfig config) {
			validate(config);
			return new LimelightObjectDetectionIO(name, this);
		}

		public Profile {
			Objects.requireNonNull(expectedPipelineType);
			Objects.requireNonNull(corners);
			Objects.requireNonNull(verticalAngle);
			Objects.requireNonNull(area);
			if (
				expectedPipelineType.isPresent() && expectedPipelineType.get().isBlank()
					|| imageWidthPixels <= 0
					|| imageHeightPixels <= 0
					|| maxDetections <= 0
					|| !Double.isFinite(connectionTimeoutSeconds)
					|| connectionTimeoutSeconds <= 0
			) {
				throw new IllegalArgumentException("Invalid Limelight object detection profile");
			}
		}

	}

	/** Atomic read of the five read-only Limelight topics polled once per robot cycle. */
	record TopicSnapshot(
		boolean hbExists,
		long hbMicros,
		double hbValue,
		boolean pipeExists,
		long pipeMicros,
		double pipeValue,
		boolean pipeTypeExists,
		long pipeTypeMicros,
		String pipeTypeValue,
		boolean t2dExists,
		long t2dMicros,
		double[] t2dValue,
		boolean rawExists,
		long rawMicros,
		double[] rawValue
	) {

		boolean samePublicationAs(TopicSnapshot other) {
			return other != null
				&& hbExists == other.hbExists
				&& hbMicros == other.hbMicros
				&& Double.doubleToRawLongBits(hbValue) == Double.doubleToRawLongBits(other.hbValue)
				&& pipeExists == other.pipeExists
				&& pipeMicros == other.pipeMicros
				&& Double.doubleToRawLongBits(pipeValue) == Double.doubleToRawLongBits(other.pipeValue)
				&& pipeTypeExists == other.pipeTypeExists
				&& pipeTypeMicros == other.pipeTypeMicros
				&& Objects.equals(pipeTypeValue, other.pipeTypeValue)
				&& t2dExists == other.t2dExists
				&& t2dMicros == other.t2dMicros
				&& Arrays.equals(t2dValue, other.t2dValue)
				&& rawExists == other.rawExists
				&& rawMicros == other.rawMicros
				&& Arrays.equals(rawValue, other.rawValue);
		}

	}

	private final String name;
	private final Profile profile;
	private final DoubleSupplier liveClock;
	private final Supplier<TopicSnapshot> transport;
	private final DoubleSubscriber heartbeat;
	private final GenericSubscriber activePipeline;
	private final StringSubscriber activePipelineType;
	private final DoubleArraySubscriber target2d;
	private final DoubleArraySubscriber rawDetections;

	private Limits limits;
	private TopicSnapshot lastSnapshot;
	private LimelightDetectorFrame pendingExposure;
	private long blockedThroughMicros;
	private long session;
	private long lastWrongPipelineMicros = -1;
	private long resetOriginMicros = -1;
	private long resetOriginFrameID = -1;
	private double deferredTearHeartbeat = Double.NaN;
	private LimelightDetectorFrame lastFrame;
	private LimelightDetectorFrame restartCandidate;
	private boolean streamInterrupted = true;

	public LimelightObjectDetectionIO(String name, Profile profile) {
		this(name, profile, LimelightHelpers.getLimelightNTTable(ObjectDetectionIO.validateName(name)), Timer::getFPGATimestamp);
	}

	LimelightObjectDetectionIO(String name, Profile profile, NetworkTable table, DoubleSupplier liveClock) {
		this.name = ObjectDetectionIO.validateName(name);
		this.profile = Objects.requireNonNull(profile);
		this.liveClock = Objects.requireNonNull(liveClock);
		var period = PubSubOption.periodic(TimeUtil.DEFAULT_CYCLE_TIME_SECONDS);
		heartbeat = table.getDoubleTopic("hb").subscribe(0, period);
		activePipeline = table.getTopic("getpipe").genericSubscribe(period);
		activePipelineType = table.getStringTopic("getpipetype").subscribe("", period);
		target2d = table.getDoubleArrayTopic("t2d").subscribe(EMPTY_DOUBLES, period);
		rawDetections = table.getDoubleArrayTopic("rawdetections").subscribe(EMPTY_DOUBLES, period);
		transport = this::readNetworkTables;
	}

	LimelightObjectDetectionIO(String name, Profile profile, DoubleSupplier liveClock, Supplier<TopicSnapshot> transport) {
		this.name = ObjectDetectionIO.validateName(name);
		this.profile = Objects.requireNonNull(profile);
		this.liveClock = Objects.requireNonNull(liveClock);
		this.transport = Objects.requireNonNull(transport);
		heartbeat = null;
		activePipeline = null;
		activePipelineType = null;
		target2d = null;
		rawDetections = null;
	}

	private TopicSnapshot readNetworkTables() {
		var hb = heartbeat.getAtomic();
		var pipe = activePipeline.get();
		double pipeNumber = pipe.getValue() instanceof Number number ? number.doubleValue() : Double.NaN;
		var pipeType = activePipelineType.getAtomic();
		var t2d = target2d.getAtomic();
		var raw = rawDetections.getAtomic();
		return new TopicSnapshot(
			heartbeat.exists(),
			hb.timestamp,
			hb.value,
			activePipeline.exists(),
			pipe.getTime(),
			pipeNumber,
			activePipelineType.exists(),
			pipeType.timestamp,
			pipeType.value,
			target2d.exists(),
			t2d.timestamp,
			t2d.value,
			rawDetections.exists(),
			raw.timestamp,
			raw.value
		);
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
		TopicSnapshot snap = transport.get();
		double now = liveClock.getAsDouble();
		if (!Double.isFinite(now)) {
			inputs.status = InputStatus.MALFORMED;
			return;
		}

		long hbMicros = snap.hbMicros();
		double hbSeconds = Conversions.microSecondsToSeconds(hbMicros);
		boolean cameraAlive = snap.hbExists() && isFresh(hbMicros, now);

		int activePipe = decodePipelineIndex(snap);

		LimelightDetectorFrame mismatch = pipelineMismatch(snap, activePipe, now, cameraAlive);
		if (mismatch != null) {
			lastSnapshot = snap;
			inputs.connected = true;
			pendingExposure = null;
			deferredTearHeartbeat = Double.NaN;
			accept(inputs, mismatch, loopSeconds);
			return;
		}

		boolean startup = !snap.hbExists() || hbMicros == 0 && snap.hbValue() == 0 && (!snap.t2dExists() || snap.t2dMicros() == 0);
		if (
			startup
				|| hbMicros > 0
					&& (streamInterrupted && hbMicros <= blockedThroughMicros || now >= hbSeconds + profile.connectionTimeoutSeconds())
		) {
			if (hbMicros > 0 && hbSeconds <= now + MAX_PUBLICATION_SKEW_SECONDS) {
				blockedThroughMicros = Math.max(blockedThroughMicros, hbMicros);
			}
			inputs.connected = false;
			inputs.status = InputStatus.NO_UPDATE;
			streamInterrupted = true;
			pendingExposure = null;
			restartCandidate = null;
			deferredTearHeartbeat = Double.NaN;
			return;
		}

		inputs.connected = true;
		// Camera heartbeat is alive, but pipeline index or targeting array has not been published yet.
		boolean missingPipeline = !snap.pipeExists() || snap.pipeMicros() <= 0 || activePipe < 0;
		boolean missingType = profile.expectedPipelineType().isPresent()
			&& (!snap.pipeTypeExists() || snap.pipeTypeMicros() <= 0 || snap.pipeTypeValue() == null || snap.pipeTypeValue().isBlank());
		boolean missingT2d = !snap.t2dExists() || snap.t2dMicros() <= 0 || snap.t2dValue() == null || snap.t2dValue().length == 0;
		if (cameraAlive && (missingPipeline || missingType || missingT2d)) {
			inputs.status = InputStatus.NO_DATA;
			streamInterrupted = true;
			pendingExposure = null;
			restartCandidate = null;
			deferredTearHeartbeat = Double.NaN;
			return;
		}

		LimelightDetectorFrame ready = null;
		if (pendingExposure != null && pendingExposure.captureSeconds() <= loopSeconds) {
			ready = pendingExposure;
			pendingExposure = null;
		}

		if (!snap.samePublicationAs(lastSnapshot)) {
			// When getpipe just switched back to the detector pipeline, ignore any frame published before the switch timestamp.
			double[] raw = snap.rawExists() && snap.rawValue() != null ? snap.rawValue() : EMPTY_DOUBLES;
			if (
				lastWrongPipelineMicros >= 0
					&& snap.pipeMicros() > lastWrongPipelineMicros
					&& (hbMicros < snap.pipeMicros()
						|| snap.t2dMicros() < snap.pipeMicros()
						|| hbMicros <= lastWrongPipelineMicros
						|| snap.t2dMicros() <= lastWrongPipelineMicros)
			) {
				lastSnapshot = snap;
				if (ready != null) {
					accept(inputs, ready, loopSeconds);
				}
				return;
			}

			long rawMicros = raw.length > 0 ? snap.rawMicros() : 0;
			long publishMicros = Math.max(hbMicros, Math.max(snap.t2dMicros(), rawMicros));
			double published = Conversions.microSecondsToSeconds(publishMicros);
			if (
				hbMicros <= 0
					|| snap.t2dMicros() <= 0
					|| raw.length > 0 && snap.rawMicros() <= 0
					|| hbSeconds > now + MAX_PUBLICATION_SKEW_SECONDS
					|| published > now + MAX_PUBLICATION_SKEW_SECONDS
			) {
				lastSnapshot = snap;
				pendingExposure = null;
				deferredTearHeartbeat = Double.NaN;
				inputs.status = InputStatus.MALFORMED;
				return;
			}

			// Defer at most one consecutive poll when t2d and rawdetections are mid-flush across an exposure boundary.
			if (
				Double.isNaN(deferredTearHeartbeat)
					&& LimelightDetectorFrame.isInFlightTear(snap.t2dValue(), snap.t2dMicros(), raw, snap.rawMicros())
			) {
				deferredTearHeartbeat = snap.hbValue();
				lastSnapshot = snap;
				if (ready != null) {
					accept(inputs, ready, loopSeconds);
				}
				return;
			}

			deferredTearHeartbeat = Double.NaN;
			lastSnapshot = snap;
			pendingExposure = null;
			var latest = LimelightDetectorFrame
				.decode(profile, limits, publishMicros, activePipe, snap.pipeTypeValue(), snap.hbValue(), snap.t2dValue(), raw);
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

	private static int decodePipelineIndex(TopicSnapshot snap) {
		if (!snap.pipeExists() || snap.pipeMicros() <= 0 || !Double.isFinite(snap.pipeValue())) {
			return -1;
		}
		int value = (int) snap.pipeValue();
		return snap.pipeValue() == value && value >= 0 && value <= 9 ? value : -1;
	}

	private boolean isFresh(long micros, double now) {
		double time = Conversions.microSecondsToSeconds(micros);
		return micros > 0 && time <= now + MAX_PUBLICATION_SKEW_SECONDS && now < time + profile.connectionTimeoutSeconds();
	}

	private LimelightDetectorFrame pipelineMismatch(TopicSnapshot snap, int activePipe, double now, boolean cameraAlive) {
		boolean wrongIndex = limits != null && activePipe >= 0 && activePipe != limits.expectedPipelineIndex();
		boolean wrongType = profile.expectedPipelineType().isPresent()
			&& snap.pipeTypeExists()
			&& snap.pipeTypeMicros() > 0
			&& snap.pipeTypeValue() != null
			&& !snap.pipeTypeValue().isBlank()
			&& !profile.expectedPipelineType().get().equals(snap.pipeTypeValue());
		if (!wrongIndex && !wrongType) {
			return null;
		}
		long topicMicros = Math.max(wrongIndex ? snap.pipeMicros() : 0, wrongType ? snap.pipeTypeMicros() : 0);
		if (topicMicros <= 0 || !cameraAlive && !isFresh(topicMicros, now)) {
			return null;
		}
		long micros = cameraAlive && isFresh(snap.hbMicros(), now) ? Math.max(topicMicros, snap.hbMicros()) : topicMicros;
		if (
			Conversions.microSecondsToSeconds(micros) > now + MAX_PUBLICATION_SKEW_SECONDS
				|| micros < lastWrongPipelineMicros
				|| lastFrame != null && micros <= lastFrame.publishMicros()
		) {
			return null;
		}
		long frame = LimelightDetectorFrame.isExactNonNegativeLong(snap.hbValue()) ? (long) snap.hbValue() : -1;
		return new LimelightDetectorFrame(InputStatus.WRONG_PIPELINE, micros, activePipe, frame);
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
		if (next.publishMicros() <= lastWrongPipelineMicros || next.publishMicros() <= blockedThroughMicros) {
			return false;
		}
		if (lastFrame != null && next.publishMicros() <= lastFrame.publishMicros()) {
			return next.publishMicros() == lastFrame.publishMicros() && next.frameID() == lastFrame.frameID();
		}
		boolean switched = lastFrame != null
			&& (lastFrame.publishMicros() < lastWrongPipelineMicros || lastFrame.pipelineIndex() != next.pipelineIndex());
		boolean counterReset = lastFrame != null
			&& (streamInterrupted || switched ? next.frameID() <= lastFrame.frameID() : next.frameID() < lastFrame.frameID());
		if (!counterReset && resetOriginMicros >= 0 && next.frameID() > resetOriginFrameID) {
			long elapsedMillis = Math.max(0L, (next.publishMicros() - resetOriginMicros) / 1_000L);
			long maxPlausibleFrameID = resetOriginFrameID
				+ elapsedMillis * MAX_POST_RESET_FRAMES_PER_MILLISECOND
				+ POST_RESET_BURST_TOLERANCE_FRAMES;
			if (next.frameID() > maxPlausibleFrameID) {
				return false;
			}
		}
		if (limits != null && limits.isExpired(next.captureSeconds(), loopSeconds)) {
			// A late first frame can corroborate a restart, but cannot advance the accepted frame or session.
			if (counterReset) {
				restartCandidate = next;
			}
			return true;
		}
		if (counterReset || switched) {
			// Confirm a live counter rollback across two advancing exposures to rule out a stray delayed packet.
			if (counterReset && !streamInterrupted && (restartCandidate == null || !next.follows(restartCandidate))) {
				restartCandidate = next;
				return false;
			}
			if (counterReset) {
				resetOriginMicros = next.publishMicros();
				resetOriginFrameID = next.frameID();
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
		if (heartbeat != null) {
			heartbeat.close();
			activePipeline.close();
			activePipelineType.close();
			target2d.close();
			rawDetections.close();
		}
	}

}
