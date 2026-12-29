package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.MathUtil;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.AreaUnit;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.CornerOrigin;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.Profile;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.VerticalAngle;
import frc.robot.vision.objectdetection.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.ObjectDetectionIO.InputStatus;
import frc.robot.vision.objectdetection.RawObjectDetection.BoundingBox;
import frc.robot.vision.objectdetection.RawObjectDetection;
import frc.utils.Conversions;
import frc.utils.math.ToleranceMath;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;

/** One normalized Limelight exposure assembled from binary NetworkTables topics (hb, getpipe, t2d and rawdetections). */
record LimelightDetectorFrame(
	InputStatus status,
	long publishMicros,
	int pipelineIndex,
	long frameID,
	double latencySeconds,
	List<RawObjectDetection> detections,
	List<Integer> malformedIndices
) {

	static final int RAW_DETECTION_STRIDE = 12;
	private static final double MAX_EXACT_INTEGRAL_DOUBLE = 9_007_199_254_740_992.0; // 2^53
	private static final double PRIMARY_MATCH_TOLERANCE = 1e-3;

	LimelightDetectorFrame(InputStatus status, long publishMicros, int pipelineIndex, long frameID) {
		this(status, publishMicros, pipelineIndex, frameID, 0, List.of(), List.of());
	}

	double captureSeconds() {
		return Conversions.microSecondsToSeconds(publishMicros) - latencySeconds;
	}

	boolean follows(LimelightDetectorFrame previous) {
		return publishMicros > previous.publishMicros && frameID > previous.frameID && captureSeconds() >= previous.captureSeconds();
	}

	static boolean isExactNonNegativeLong(double value) {
		return Double.isFinite(value) && value >= 0 && value <= MAX_EXACT_INTEGRAL_DOUBLE && value == Math.rint(value);
	}

	static boolean isExactNonNegativeInt(double value) {
		return Double.isFinite(value) && value >= 0 && value <= Integer.MAX_VALUE && value == (int) value;
	}

	static boolean hasWellFormedSummary(double[] t2d, double[] rawDetections) {
		return t2d != null
			&& t2d.length == LimelightTarget2dValues.AMOUNT_OF_TARGET2D_VALUES
			&& rawDetections != null
			&& rawDetections.length % RAW_DETECTION_STRIDE == 0
			&& (t2d[0] == 0.0 || t2d[0] == 1.0)
			&& isExactNonNegativeInt(t2d[1])
			&& (t2d[0] == 1.0) == ((int) t2d[1] > 0);
	}

	/**
	 * True when t2d and rawdetections came from two different NT4 timestamps and disagree on target presence or the primary target, indicating
	 * an in-flight multi-topic flush across consecutive exposures.
	 */
	static boolean isInFlightTear(double[] t2d, long t2dMicros, double[] rawDetections, long rawMicros) {
		if (t2dMicros == rawMicros || !hasWellFormedSummary(t2d, rawDetections)) {
			return false;
		}
		boolean valid = t2d[0] == 1.0;
		int rawCount = rawDetections.length / RAW_DETECTION_STRIDE;
		if (valid != (rawCount > 0)) {
			return true;
		}
		return valid && !containsPrimaryTarget(t2d, rawDetections, rawCount);
	}

	private static boolean containsPrimaryTarget(double[] t2d, double[] rawDetections, int rawCount) {
		double primaryClass = t2d[10];
		double primaryYaw = t2d[6];
		double primaryPitch = t2d[7];
		double primaryArea = t2d[8];
		if (
			!isExactNonNegativeInt(primaryClass)
				|| !Double.isFinite(primaryYaw)
				|| !Double.isFinite(primaryPitch)
				|| !Double.isFinite(primaryArea)
		) {
			return false;
		}
		for (int i = 0; i < rawCount; i++) {
			int base = i * RAW_DETECTION_STRIDE;
			if (
				rawDetections[base] == primaryClass
					&& Math.abs(rawDetections[base + 1] - primaryYaw) <= PRIMARY_MATCH_TOLERANCE
					&& Math.abs(rawDetections[base + 2] - primaryPitch) <= PRIMARY_MATCH_TOLERANCE
					&& Math.abs(rawDetections[base + 3] - primaryArea) <= PRIMARY_MATCH_TOLERANCE
			) {
				return true;
			}
		}
		return false;
	}

	static LimelightDetectorFrame decode(
		Profile profile,
		Limits limits,
		long publishMicros,
		int pipelineIndex,
		String pipelineType,
		double heartbeat,
		double[] t2d,
		double[] rawDetections
	) {
		int reportedPipeline = pipelineIndex >= 0 && pipelineIndex <= 9 ? pipelineIndex : -1;
		long frame = isExactNonNegativeLong(heartbeat) ? (long) heartbeat : -1;
		try {
			require(reportedPipeline >= 0 && frame >= 0);
			if (profile.expectedPipelineType().isPresent()) {
				require(pipelineType != null && !pipelineType.isBlank());
				if (!profile.expectedPipelineType().get().equals(pipelineType)) {
					return new LimelightDetectorFrame(InputStatus.WRONG_PIPELINE, publishMicros, reportedPipeline, frame);
				}
			}
			if (limits != null && reportedPipeline != limits.expectedPipelineIndex()) {
				return new LimelightDetectorFrame(InputStatus.WRONG_PIPELINE, publishMicros, reportedPipeline, frame);
			}
			require(hasWellFormedSummary(t2d, rawDetections));
			boolean hasTargets = t2d[0] == 1.0;
			int count = rawDetections.length / RAW_DETECTION_STRIDE;
			require(hasTargets == (count > 0));
			double processingMillis = t2d[2];
			double captureMillis = t2d[3];
			double latency = Limelight.getTargetLatencySeconds(processingMillis, captureMillis);
			require(Double.isFinite(processingMillis) && processingMillis >= 0 && Double.isFinite(captureMillis) && captureMillis >= 0);
			require(Double.isFinite(latency));
			if (count > profile.maxDetections() || limits != null && count > limits.maximumDetections()) {
				return new LimelightDetectorFrame(InputStatus.OVERFLOW, publishMicros, reportedPipeline, frame);
			}

			var detections = new ArrayList<RawObjectDetection>(count);
			var malformed = new ArrayList<Integer>();
			for (int i = 0; i < count; i++) {
				try {
					detections.add(normalize(rawDetections, i * RAW_DETECTION_STRIDE, profile));
				} catch (IllegalArgumentException exception) {
					malformed.add(i);
				}
			}
			// A corrupt non-empty detection array must never masquerade as a verified empty scene.
			require(count == 0 || !detections.isEmpty());
			return new LimelightDetectorFrame(
				InputStatus.FRAME,
				publishMicros,
				reportedPipeline,
				frame,
				latency,
				List.copyOf(detections),
				List.copyOf(malformed)
			);
		} catch (IllegalArgumentException exception) {
			return new LimelightDetectorFrame(InputStatus.MALFORMED, publishMicros, reportedPipeline, frame);
		}
	}

	private static RawObjectDetection normalize(double[] rawDetections, int base, Profile profile) {
		double rawClass = rawDetections[base];
		require(isExactNonNegativeInt(rawClass));
		double yawDegrees = rawDetections[base + 1];
		double pitchDegrees = rawDetections[base + 2];
		require(Double.isFinite(yawDegrees) && Double.isFinite(pitchDegrees) && Math.abs(yawDegrees) < 90 && Math.abs(pitchDegrees) < 90);
		double area = rawDetections[base + 3] * (profile.area() == AreaUnit.FRACTION ? 100 : 1);
		require(ToleranceMath.isInRange(area, 0, 100));
		return new RawObjectDetection(
			(int) rawClass,
			OptionalDouble.empty(),
			toRobotRadians(-yawDegrees),
			toRobotRadians(profile.verticalAngle() == VerticalAngle.POSITIVE_DOWN ? -pitchDegrees : pitchDegrees),
			area,
			boundingBox(rawDetections, base + 4, profile),
			Optional.empty()
		);
	}

	private static double toRobotRadians(double degrees) {
		return degrees == 0 ? 0 : Math.toRadians(degrees);
	}

	private static Optional<BoundingBox> boundingBox(double[] rawDetections, int cornerOffset, Profile profile) {
		boolean allZero = true;
		for (int i = 0; i < 8; i++) {
			double coordinate = rawDetections[cornerOffset + i];
			require(Double.isFinite(coordinate));
			if (coordinate != 0) {
				allZero = false;
			}
		}
		// When corner output is unchecked in the Limelight UI, rawdetections pads all eight corner slots with 0.0.
		if (allZero) {
			return Optional.empty();
		}

		double left = profile.imageWidthPixels();
		double top = profile.imageHeightPixels();
		double right = 0;
		double bottom = 0;
		CornerOrigin origin = profile.corners();
		for (int i = 0; i < 8; i += 2) {
			double x = rawDetections[cornerOffset + i];
			double y = rawDetections[cornerOffset + i + 1];
			if (origin != CornerOrigin.TOP_LEFT) {
				x += profile.imageWidthPixels() / 2.0;
				y = profile.imageHeightPixels() / 2.0 + (origin == CornerOrigin.CENTER_RIGHT_UP ? -y : y);
			}
			// Preserve the bearing of a partially clipped target while flagging edge contact for width-sensitive consumers.
			x = MathUtil.clamp(x, 0, profile.imageWidthPixels());
			y = MathUtil.clamp(y, 0, profile.imageHeightPixels());
			left = Math.min(left, x);
			right = Math.max(right, x);
			top = Math.min(top, y);
			bottom = Math.max(bottom, y);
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
