package frc.robot.vision.cameras.limelight;

import edu.wpi.first.wpilibj.Timer;
import frc.robot.vision.objectdetection.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.ObjectDetectionConfig;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.TimestampOrigin;
import frc.robot.vision.objectdetection.ObjectDetectionIO;
import frc.utils.Conversions;
import frc.utils.limelight.LimelightHelpers;

import java.util.Objects;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Read-only Limelight neural detections. Each NetworkTables value is timestamped independently. */
public class LimelightObjectDetectionIO implements ObjectDetectionIO {

	public static final int LIMELIGHT_4_WIDTH_PIXELS = 1280;
	public static final int LIMELIGHT_4_HEIGHT_PIXELS = 800;

	private static final double MAX_PUBLICATION_SKEW_SECONDS = 0.015;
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
		CornerOrigin corners,
		VerticalAngle verticalAngle,
		AreaUnit area
	) {

		public Profile(
			int imageWidthPixels,
			int imageHeightPixels,
			int maxDetections,
			CornerOrigin corners,
			VerticalAngle verticalAngle,
			AreaUnit area
		) {
			this(Optional.empty(), imageWidthPixels, imageHeightPixels, maxDetections, corners, verticalAngle, area);
		}

		/** Standard full-resolution Limelight 4 (1280x800) preset using top-left rawdetections corners, positive-up pitch and percent area. */
		public static Profile limelight4(int maxDetections) {
			return limelight4(maxDetections, CornerOrigin.TOP_LEFT, VerticalAngle.POSITIVE_UP, AreaUnit.PERCENT);
		}

		public static Profile limelight4(int maxDetections, CornerOrigin corners, VerticalAngle verticalAngle, AreaUnit area) {
			return new Profile(
				Optional.empty(),
				LIMELIGHT_4_WIDTH_PIXELS,
				LIMELIGHT_4_HEIGHT_PIXELS,
				maxDetections,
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
			) {
				throw new IllegalArgumentException("Invalid Limelight object detection profile");
			}
		}

	}

	record TopicSnapshot(
		boolean connected,
		long pipeMicros,
		double pipeValue,
		long pipeTypeMicros,
		String pipeTypeValue,
		long t2dMicros,
		double[] t2dValue,
		long rawMicros,
		double[] rawValue
	) {

		int pipelineIndex() {
			int index = (int) pipeValue;
			return pipeValue == index && index >= 0 && index <= 9 ? index : -1;
		}

		long publishMicros() {
			return rawValue.length == 0 ? t2dMicros : Math.max(t2dMicros, rawMicros);
		}

		boolean sameMeasurementsAs(TopicSnapshot previous) {
			return previous != null && t2dMicros == previous.t2dMicros && rawMicros == previous.rawMicros;
		}

	}

	private final String name;
	private final Profile profile;
	private final DoubleSupplier liveClock;
	private final Supplier<TopicSnapshot> transport;

	private Limits limits;
	private TopicSnapshot lastSnapshot;
	private LimelightDetectorFrame pendingExposure;
	private long blockedThroughMicros;
	private long lastFrameMicros = -1;
	private long session;
	private int lastTargetCount = -1;
	private long wrongPipelineMicros;
	private boolean inconsistentTargets;

	public LimelightObjectDetectionIO(String name, Profile profile) {
		this(name, profile, Timer::getFPGATimestamp, createTransport(ObjectDetectionIO.validateName(name)));
	}

	LimelightObjectDetectionIO(String name, Profile profile, DoubleSupplier liveClock, Supplier<TopicSnapshot> transport) {
		this.name = ObjectDetectionIO.validateName(name);
		this.profile = Objects.requireNonNull(profile);
		this.liveClock = Objects.requireNonNull(liveClock);
		this.transport = Objects.requireNonNull(transport);
	}

	// LimelightHelpers owns the shared entries. Read each value and its publication time together.
	static Supplier<TopicSnapshot> createTransport(String name) {
		var pipeline = LimelightHelpers.getLimelightNTTableEntry(name, "getpipe");
		var pipelineType = LimelightHelpers.getLimelightNTTableEntry(name, "getpipetype");
		var target2d = LimelightHelpers.getLimelightDoubleArrayEntry(name, "t2d");
		var rawDetections = LimelightHelpers.getLimelightDoubleArrayEntry(name, "rawdetections");

		return () -> {
			var pipe = pipeline.getValue();
			var type = pipelineType.getValue();
			var target = target2d.getAtomic();
			var raw = rawDetections.getAtomic();
			boolean hasType = pipelineType.exists() && type.isString();
			boolean hasRaw = rawDetections.exists();
			return new TopicSnapshot(
				pipeline.exists(),
				pipe.getTime(),
				pipe.getValue() instanceof Number number ? number.doubleValue() : Double.NaN,
				hasType ? type.getTime() : 0,
				hasType ? type.getString() : "",
				target.timestamp,
				target2d.exists() ? target.value : EMPTY_DOUBLES,
				hasRaw ? raw.timestamp : 0,
				hasRaw ? raw.value : EMPTY_DOUBLES
			);
		};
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
		var snapshot = transport.get();
		double now = liveClock.getAsDouble();
		inputs.connected = snapshot.connected();
		inputs.session = session;
		inputs.hasFrameCounter = false;
		if (!Double.isFinite(now)) {
			inputs.status = InputStatus.MALFORMED;
			return;
		}

		if (!inputs.connected) {
			if (!isFuture(snapshot.publishMicros(), now)) {
				blockedThroughMicros = Math.max(blockedThroughMicros, snapshot.publishMicros());
			}
			if (pendingExposure != null) {
				blockedThroughMicros = Math.max(blockedThroughMicros, pendingExposure.publishMicros());
			}
			clearPending();
			return;
		}
		if (!checkPipeline(inputs, snapshot, now)) {
			return;
		}
		if (snapshot.t2dValue().length == 0) {
			clearPending();
			inputs.status = InputStatus.NO_DATA;
			return;
		}

		var frame = nextFrame(snapshot, now, loopSeconds);
		if (frame == null) {
			return;
		}
		inputs.status = frame.status();
		inputs.pipelineIndex = frame.pipelineIndex();
		inputs.frameID = frame.publishMicros();
		inputs.publishMicros = frame.publishMicros();
		if (frame.status() == InputStatus.FRAME) {
			inputs.captureTimeSeconds = frame.captureSeconds();
			inputs.latencySeconds = frame.latencySeconds();
			inputs.timestampOrigin = TimestampOrigin.PUBLICATION_MINUS_LATENCY;
			inputs.setDetections(frame.detections(), frame.malformedIndices());
			if (limits == null || !limits.isExpired(inputs.captureTimeSeconds, loopSeconds)) {
				lastFrameMicros = frame.publishMicros();
			}
		}
	}

	private LimelightDetectorFrame nextFrame(TopicSnapshot snapshot, double now, double loopSeconds) {
		var next = snapshot.sameMeasurementsAs(lastSnapshot) ? null : readMeasurement(snapshot, now);
		lastSnapshot = snapshot;
		if (next != null && (next.status() != InputStatus.FRAME || next.captureSeconds() <= loopSeconds)) {
			pendingExposure = null;
			return next;
		}

		// A new exposure can arrive after the loop started. Deliver the previous one when it becomes due.
		var ready = pendingExposure != null && pendingExposure.captureSeconds() <= loopSeconds ? pendingExposure : null;
		if (ready != null || next != null) {
			pendingExposure = next;
		}
		return ready;
	}

	private boolean checkPipeline(ObjectDetectionInputs inputs, TopicSnapshot snapshot, double now) {
		int index = snapshot.pipelineIndex();
		boolean checkType = profile.expectedPipelineType().isPresent();
		boolean wrongIndex = limits != null && snapshot.pipeMicros() > 0 && index >= 0 && index != limits.expectedPipelineIndex();
		boolean missingType = checkType && (snapshot.pipeTypeMicros() <= 0 || snapshot.pipeTypeValue().isBlank());
		boolean wrongType = checkType && !missingType && !profile.expectedPipelineType().get().equals(snapshot.pipeTypeValue());
		if (wrongIndex || wrongType) {
			long changed = Math.max(wrongIndex ? snapshot.pipeMicros() : 0, wrongType ? snapshot.pipeTypeMicros() : 0);
			if (changed <= lastFrameMicros || changed < wrongPipelineMicros || isFuture(changed, now)) {
				inputs.status = InputStatus.OUT_OF_ORDER;
				return false;
			}
			wrongPipelineMicros = changed;
			clearPending();
			inputs.status = InputStatus.WRONG_PIPELINE;
			inputs.pipelineIndex = index;
			inputs.publishMicros = changed;
			return false;
		}
		if (index < 0 || snapshot.pipeMicros() <= 0 || missingType) {
			clearPending();
			inputs.status = InputStatus.NO_DATA;
			return false;
		}
		if (wrongPipelineMicros > 0) {
			long changed = checkType ? Math.max(snapshot.pipeMicros(), snapshot.pipeTypeMicros()) : snapshot.pipeMicros();
			if (changed <= wrongPipelineMicros || isFuture(changed, now)) {
				inputs.status = InputStatus.OUT_OF_ORDER;
				return false;
			}
			// Latch the return once. Republishing the same pipeline must not move this boundary.
			blockedThroughMicros = Math.max(blockedThroughMicros, changed - 1);
			wrongPipelineMicros = 0;
			inputs.session = ++session;
		}
		return true;
	}

	private LimelightDetectorFrame readMeasurement(TopicSnapshot snapshot, double now) {
		if (
			snapshot.t2dMicros() <= 0 || snapshot.rawValue().length > 0 && snapshot.rawMicros() <= 0 || isFuture(snapshot.publishMicros(), now)
		) {
			return new LimelightDetectorFrame(InputStatus.MALFORMED, snapshot);
		}
		if (pendingExposure != null && snapshot.publishMicros() <= pendingExposure.publishMicros()) {
			return null;
		}
		if (snapshot.publishMicros() < lastFrameMicros) {
			return new LimelightDetectorFrame(InputStatus.OUT_OF_ORDER, snapshot);
		}
		if (snapshot.t2dMicros() <= blockedThroughMicros) {
			return null;
		}

		var frame = LimelightDetectorFrame.decode(profile, limits, snapshot);
		if (frame.status() == InputStatus.NO_UPDATE) {
			if (inconsistentTargets) {
				return new LimelightDetectorFrame(InputStatus.MALFORMED, snapshot);
			}
			inconsistentTargets = true;
			return null;
		}

		inconsistentTargets = false;
		if (frame.status() == InputStatus.FRAME) {
			// Raw detections are unfiltered. Only defer a count transition that precedes its raw update.
			boolean countChangedFirst = lastSnapshot != null
				&& lastTargetCount >= 0
				&& frame.targetCount() != lastTargetCount
				&& frame.targetCount() != frame.detections().size() + frame.malformedIndices().size()
				&& snapshot.t2dMicros() > lastSnapshot.t2dMicros()
				&& snapshot.rawMicros() == lastSnapshot.rawMicros();
			lastTargetCount = frame.targetCount();
			if (countChangedFirst) {
				return null;
			}
		}
		return frame;
	}

	private void clearPending() {
		lastSnapshot = null;
		pendingExposure = null;
		inconsistentTargets = false;
		lastTargetCount = -1;
	}

	private static boolean isFuture(long micros, double now) {
		return Conversions.microSecondsToSeconds(micros) > now + MAX_PUBLICATION_SKEW_SECONDS;
	}

}
