package frc.robot.vision.cameras.limelight;

import com.fasterxml.jackson.core.JsonProcessingException;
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
import frc.utils.limelight.LimelightHelpers.DetectorResults;
import frc.utils.limelight.LimelightHelpers.DetectorTarget;
import frc.utils.math.ToleranceMath;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;

/** One Limelight exposure with the camera's frame counter and robot-clock publication time. */
record LimelightDetectorFrame(
	InputStatus status,
	long publishMicros,
	int pipelineIndex,
	long frameID,
	long cameraUptimeMicros,
	double latencySeconds,
	List<RawObjectDetection> detections,
	List<Integer> malformedIndices
) {

	private static final long RESTART_CLOCK_TOLERANCE_MICROS = 1_000_000L;

	LimelightDetectorFrame(InputStatus status, long micros, int pipeline, long frame) {
		this(status, micros, pipeline, frame, -1, 0, List.of(), List.of());
	}

	double captureSeconds() {
		return Conversions.microSecondsToSeconds(publishMicros) - latencySeconds;
	}

	boolean follows(LimelightDetectorFrame previous) {
		return publishMicros > previous.publishMicros
			&& cameraUptimeMicros > previous.cameraUptimeMicros
			&& frameID > previous.frameID
			&& captureSeconds() >= previous.captureSeconds();
	}

	boolean counterResetAfter(LimelightDetectorFrame previous) {
		return frameID < previous.frameID && cameraUptimeMicros > previous.cameraUptimeMicros;
	}

	boolean couldBeClockResetAfter(LimelightDetectorFrame previous) {
		// A restarted counter can already be ahead. In that case require the full uptime to fit between publications.
		return cameraUptimeMicros < previous.cameraUptimeMicros
			&& (frameID <= previous.frameID
				? bootedAfter(previous.publishMicros)
				: cameraUptimeMicros <= publishMicros - previous.publishMicros);
	}

	boolean bootedAfter(long previousMicros) {
		// Allow timing jitter across the independent camera and robot clocks.
		return cameraUptimeMicros - RESTART_CLOCK_TOLERANCE_MICROS <= publishMicros - previousMicros;
	}

	static LimelightDetectorFrame decode(String payload, Profile profile, long micros) {
		return decode(payload, profile, micros, null);
	}

	static LimelightDetectorFrame decode(String payload, Profile profile, long micros, Limits limits) {
		if (payload != null && payload.length() > profile.maxPayloadCharacters()) {
			return new LimelightDetectorFrame(InputStatus.OVERFLOW, micros, -1, -1);
		}
		int pipeline = -1;
		long frame = -1;
		try {
			var data = new DetectorResults(payload);
			require(data.pipelineID >= 0);
			pipeline = data.pipelineID;
			require(data.frameID >= 0);
			frame = data.frameID;
			require(data.pipelineType != null && !data.pipelineType.isBlank());
			if (!profile.expectedPipelineType().equals(data.pipelineType) || limits != null && pipeline != limits.expectedPipelineIndex()) {
				return new LimelightDetectorFrame(InputStatus.WRONG_PIPELINE, micros, pipeline, frame);
			}
			int count = data.targetCount();
			double latency = Limelight.getTargetLatencySeconds(data.pipelineLatency, data.captureLatency);
			require(data.timestampMicros >= 0 && data.pipelineLatency >= 0 && data.captureLatency >= 0 && Double.isFinite(latency));
			if (count > profile.maxDetections() || limits != null && count > limits.maximumDetections()) {
				return new LimelightDetectorFrame(InputStatus.OVERFLOW, micros, pipeline, frame);
			}

			var detections = new ArrayList<RawObjectDetection>(count);
			var malformed = new ArrayList<Integer>();
			for (int i = 0; i < count; i++) {
				try {
					detections.add(normalize(data.target(i), profile));
				} catch (JsonProcessingException | IllegalArgumentException exception) {
					malformed.add(i);
				}
			}
			// A broken list must never look like a camera reporting a clear scene.
			require(count == 0 || !detections.isEmpty());
			return new LimelightDetectorFrame(
				InputStatus.FRAME,
				micros,
				pipeline,
				frame,
				data.timestampMicros,
				latency,
				List.copyOf(detections),
				List.copyOf(malformed)
			);
		} catch (JsonProcessingException | IllegalArgumentException exception) {
			return new LimelightDetectorFrame(InputStatus.MALFORMED, micros, pipeline, frame);
		}
	}

	private static RawObjectDetection normalize(DetectorTarget target, Profile profile) {
		require(target.className == null || !target.className.isBlank());
		double yaw = target.tx_nocrosshair;
		double pitch = target.ty_nocrosshair;
		require(Math.abs(yaw) < 90 && Math.abs(pitch) < 90);
		double area = target.ta * (profile.area() == AreaUnit.FRACTION ? 100 : 1);
		require(ToleranceMath.isInRange(area, 0, 100));
		require(Double.isNaN(target.confidence) || ToleranceMath.isInRange(target.confidence, 0, 1));
		return new RawObjectDetection(
			(int) target.classID,
			Double.isNaN(target.confidence) ? OptionalDouble.empty() : OptionalDouble.of(target.confidence),
			toRobotRadians(-yaw),
			toRobotRadians(profile.verticalAngle() == VerticalAngle.POSITIVE_DOWN ? -pitch : pitch),
			area,
			boundingBox(target.cornerPixels(), profile),
			Optional.ofNullable(target.className)
		);
	}

	private static double toRobotRadians(double degrees) {
		return degrees == 0 ? 0 : Math.toRadians(degrees);
	}

	private static Optional<BoundingBox> boundingBox(double[] points, Profile profile) {
		if (points.length == 0) {
			return Optional.empty();
		}
		double left = profile.imageWidthPixels();
		double top = profile.imageHeightPixels();
		double right = 0;
		double bottom = 0;
		CornerOrigin origin = profile.corners();
		for (int i = 0; i < points.length; i += 2) {
			double x = points[i];
			double y = points[i + 1];
			if (origin != CornerOrigin.TOP_LEFT) {
				x += profile.imageWidthPixels() / 2.0;
				y = profile.imageHeightPixels() / 2.0 + (origin == CornerOrigin.CENTER_RIGHT_UP ? -y : y);
			}
			// Preserve the bearing of a partially visible target. Width-based ranging rejects edge contact.
			require(Double.isFinite(x) && Double.isFinite(y));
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
			throw new IllegalArgumentException("Malformed Limelight detector publication");
		}
	}

}
