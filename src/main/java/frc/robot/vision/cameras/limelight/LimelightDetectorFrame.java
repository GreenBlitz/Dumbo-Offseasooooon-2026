package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.MathUtil;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.AreaUnit;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.CornerOrigin;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.Profile;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.TopicSnapshot;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.VerticalAngle;
import frc.robot.vision.objectdetection.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.ObjectDetectionIO.InputStatus;
import frc.robot.vision.objectdetection.RawObjectDetection.BoundingBox;
import frc.robot.vision.objectdetection.RawObjectDetection;
import frc.utils.Conversions;
import frc.utils.limelight.LimelightHelpersAdditions;
import frc.utils.limelight.LimelightHelpers.RawDetection;
import frc.utils.math.ToleranceMath;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;

import static frc.utils.limelight.LimelightHelpersAdditions.RAW_DETECTION_STRIDE;

/** One neural detection measurement decoded from the two timestamped Limelight arrays. */
record LimelightDetectorFrame(
	InputStatus status,
	long publishMicros,
	int pipelineIndex,
	double latencySeconds,
	int targetCount,
	List<RawObjectDetection> detections,
	List<Integer> malformedIndices
) {

	private static final double PRIMARY_MATCH_TOLERANCE = 1e-3;

	LimelightDetectorFrame(InputStatus status, TopicSnapshot snapshot) {
		this(status, snapshot.publishMicros(), snapshot.pipelineIndex(), 0, 0, List.of(), List.of());
	}

	double captureSeconds() {
		return Conversions.microSecondsToSeconds(publishMicros) - latencySeconds;
	}

	private static boolean isExactNonNegativeInt(double value) {
		return value >= 0 && value == (int) value;
	}

	static LimelightDetectorFrame decode(Profile profile, Limits limits, TopicSnapshot snapshot) {
		double[] t2d = snapshot.t2dValue();
		double[] raw = snapshot.rawValue();
		// The supplied parsers default invalid lengths to empty and cast integer fields.
		if (
			t2d.length != LimelightTarget2dValues.AMOUNT_OF_TARGET2D_VALUES
				|| raw.length % RAW_DETECTION_STRIDE != 0
				|| (t2d[0] != 0 && t2d[0] != 1)
				|| !isExactNonNegativeInt(t2d[1])
				|| t2d[0] == 1 && !isExactNonNegativeInt(t2d[10])
		) {
			return new LimelightDetectorFrame(InputStatus.MALFORMED, snapshot);
		}

		var target = LimelightTarget2dValues.fromArray(t2d);
		double processingMillis = target.targetLatencyMilliseconds();
		double captureMillis = target.captureLatencyMilliseconds();
		double latency = Limelight.getTargetLatencySeconds(processingMillis, captureMillis);
		if (
			target.isValid() != (target.targetCount() > 0)
				|| processingMillis < 0
				|| captureMillis < 0
				|| !Double.isFinite(latency)
				|| latency > Conversions.microSecondsToSeconds(snapshot.publishMicros())
		) {
			return new LimelightDetectorFrame(InputStatus.MALFORMED, snapshot);
		}

		int count = raw.length / RAW_DETECTION_STRIDE;
		if (count > profile.maxDetections() || limits != null && count > limits.maximumDetections()) {
			return new LimelightDetectorFrame(InputStatus.OVERFLOW, snapshot);
		}

		var detections = LimelightHelpersAdditions.parseRawDetections(raw);
		boolean foundPrimary = false;
		var normalized = new ArrayList<RawObjectDetection>(count);
		var malformed = new ArrayList<Integer>();
		for (int i = 0; i < count; i++) {
			try {
				require(isExactNonNegativeInt(raw[i * RAW_DETECTION_STRIDE]));
				foundPrimary = foundPrimary || matchesPrimaryTarget(target, detections[i]);
				normalized.add(normalize(detections[i], profile));
			} catch (IllegalArgumentException exception) {
				malformed.add(i);
			}
		}
		if (target.isValid() ? !foundPrimary : count > 0) {
			// Different publications can briefly disagree while the second topic catches up.
			return new LimelightDetectorFrame(
				snapshot.t2dMicros() == snapshot.rawMicros() ? InputStatus.MALFORMED : InputStatus.NO_UPDATE,
				snapshot
			);
		}

		if (count > 0 && normalized.isEmpty()) {
			return new LimelightDetectorFrame(InputStatus.MALFORMED, snapshot);
		}
		return new LimelightDetectorFrame(
			InputStatus.FRAME,
			snapshot.publishMicros(),
			snapshot.pipelineIndex(),
			latency,
			target.targetCount(),
			List.copyOf(normalized),
			List.copyOf(malformed)
		);
	}

	private static boolean matchesPrimaryTarget(LimelightTarget2dValues target, RawDetection detection) {
		return detection.classId() == target.targetDetectorClassIndex()
			&& Math.abs(detection.txnc() - target.targetXNoCrosshair().getDegrees()) <= PRIMARY_MATCH_TOLERANCE
			&& Math.abs(detection.tync() - target.targetYNoCrosshair().getDegrees()) <= PRIMARY_MATCH_TOLERANCE
			&& Math.abs(detection.ta() - target.targetAreaPercentage()) <= PRIMARY_MATCH_TOLERANCE;
	}

	private static RawObjectDetection normalize(RawDetection detection, Profile profile) {
		double yawDegrees = detection.txnc();
		double pitchDegrees = detection.tync();
		require(Math.abs(yawDegrees) < 90 && Math.abs(pitchDegrees) < 90);
		double area = detection.ta() * (profile.area() == AreaUnit.FRACTION ? 100 : 1);
		require(ToleranceMath.isInRange(area, 0, 100));
		return new RawObjectDetection(
			detection.classId(),
			OptionalDouble.empty(),
			toRobotRadians(-yawDegrees),
			toRobotRadians(profile.verticalAngle() == VerticalAngle.POSITIVE_DOWN ? -pitchDegrees : pitchDegrees),
			area,
			boundingBox(detection, profile),
			Optional.empty()
		);
	}

	private static double toRobotRadians(double degrees) {
		return degrees == 0 ? 0 : Math.toRadians(degrees);
	}

	private static Optional<BoundingBox> boundingBox(RawDetection detection, Profile profile) {
		double[] corners = {
			detection.corner0_X(),
			detection.corner0_Y(),
			detection.corner1_X(),
			detection.corner1_Y(),
			detection.corner2_X(),
			detection.corner2_Y(),
			detection.corner3_X(),
			detection.corner3_Y()};
		boolean allZero = true;
		double left = profile.imageWidthPixels();
		double top = profile.imageHeightPixels();
		double right = 0;
		double bottom = 0;
		CornerOrigin origin = profile.corners();
		for (int i = 0; i < corners.length; i += 2) {
			double x = corners[i];
			double y = corners[i + 1];
			require(Double.isFinite(x) && Double.isFinite(y));
			allZero &= x == 0 && y == 0;
			if (origin != CornerOrigin.TOP_LEFT) {
				x = profile.imageWidthPixels() / 2.0 + x;
				y = profile.imageHeightPixels() / 2.0 + (origin == CornerOrigin.CENTER_RIGHT_UP ? -y : y);
			}
			x = MathUtil.clamp(x, 0, profile.imageWidthPixels());
			y = MathUtil.clamp(y, 0, profile.imageHeightPixels());
			left = Math.min(left, x);
			top = Math.min(top, y);
			right = Math.max(right, x);
			bottom = Math.max(bottom, y);
		}
		// Limelight pads disabled corner output with zeros.
		if (allZero) {
			return Optional.empty();
		}
		require(right > left && bottom > top);
		return Optional.of(BoundingBox.fromEdges(left, top, right, bottom));
	}

	private static void require(boolean valid) {
		if (!valid) {
			throw new IllegalArgumentException("Malformed Limelight binary detector sample");
		}
	}

}
