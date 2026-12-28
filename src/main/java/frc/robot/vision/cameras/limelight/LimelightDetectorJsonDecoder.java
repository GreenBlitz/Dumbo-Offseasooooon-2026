package frc.robot.vision.cameras.limelight;

import com.fasterxml.jackson.core.JsonParser;
import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.DeserializationFeature;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.json.JsonMapper;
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

/** Only fields belonging to this exposure. Never fill gaps from other NT topics. */
final class LimelightDetectorJsonDecoder {

	private static final long RESTART_CLOCK_TOLERANCE_MICROS = 1_000_000L;
	private static final JsonMapper MAPPER = JsonMapper.builder()
		.enable(DeserializationFeature.USE_BIG_DECIMAL_FOR_FLOATS)
		.enable(DeserializationFeature.FAIL_ON_TRAILING_TOKENS)
		.enable(JsonParser.Feature.STRICT_DUPLICATE_DETECTION)
		.build();

	record DecodeResult(
		InputStatus status,
		long publishMicros,
		int pipelineIndex,
		long frameID,
		long cameraUptimeMicros,
		double latencySeconds,
		List<RawObjectDetection> detections,
		List<Integer> malformedIndices
	) {

		private DecodeResult(InputStatus status, long micros, int pipeline, long frame) {
			this(status, micros, pipeline, frame, -1, 0, List.of(), List.of());
		}

		double captureSeconds() {
			return Conversions.microSecondsToSeconds(publishMicros) - latencySeconds;
		}

		boolean follows(DecodeResult previous) {
			return publishMicros > previous.publishMicros
				&& cameraUptimeMicros > previous.cameraUptimeMicros
				&& frameID > previous.frameID
				&& captureSeconds() >= previous.captureSeconds();
		}

		boolean counterResetAfter(DecodeResult previous) {
			return frameID < previous.frameID && cameraUptimeMicros > previous.cameraUptimeMicros;
		}

		boolean couldBeClockResetAfter(DecodeResult previous) {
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

	}

	private LimelightDetectorJsonDecoder() {}

	static DecodeResult decode(String payload, Profile profile, long micros) {
		return decode(payload, profile, micros, null);
	}

	static DecodeResult decode(String payload, Profile profile, long micros, Limits limits) {
		if (payload != null && payload.length() > profile.maxPayloadCharacters()) {
			return new DecodeResult(InputStatus.OVERFLOW, micros, -1, -1);
		}
		int pipeline = -1;
		long frame = -1;
		try {
			var data = MAPPER.readTree(payload);
			pipeline = index(data, "pID");
			frame = counter(data, "fidx");
			String type = data.path("pTYPE").textValue();
			require(type != null && !type.isBlank());
			if (!profile.expectedPipelineType().equals(type) || limits != null && pipeline != limits.expectedPipelineIndex()) {
				return new DecodeResult(InputStatus.WRONG_PIPELINE, micros, pipeline, frame);
			}
			long uptime = counter(data, "ts_us");
			double processing = number(data, "tl");
			double capture = number(data, "cl");
			double latency = Limelight.getTargetLatencySeconds(processing, capture);
			require(processing >= 0 && capture >= 0 && Double.isFinite(latency));
			var targets = data.path("Detector");
			require(targets.isArray() && index(data, "v") == (targets.isEmpty() ? 0 : 1));
			if (targets.size() > profile.maxDetections() || limits != null && targets.size() > limits.maximumDetections()) {
				return new DecodeResult(InputStatus.OVERFLOW, micros, pipeline, frame);
			}

			var detections = new ArrayList<RawObjectDetection>(targets.size());
			var malformed = new ArrayList<Integer>();
			for (int i = 0; i < targets.size(); i++) {
				try {
					detections.add(normalize(targets.get(i), profile));
				} catch (IllegalArgumentException exception) {
					malformed.add(i);
				}
			}
			// A broken list must never look like a camera reporting a clear scene.
			require(!detections.isEmpty() || malformed.isEmpty());
			return new DecodeResult(
				InputStatus.FRAME,
				micros,
				pipeline,
				frame,
				uptime,
				latency,
				List.copyOf(detections),
				List.copyOf(malformed)
			);
		} catch (JsonProcessingException | IllegalArgumentException exception) {
			return new DecodeResult(InputStatus.MALFORMED, micros, pipeline, frame);
		}
	}

	private static RawObjectDetection normalize(JsonNode target, Profile profile) {
		int id = index(target, "classID");
		var label = target.get("class");
		require(label == null || label.isTextual() && !label.textValue().isBlank());

		double yaw = number(target, "tx_nocross");
		double pitch = number(target, "ty_nocross");
		require(Math.abs(yaw) < 90 && Math.abs(pitch) < 90);
		double area = number(target, "ta") * (profile.area() == AreaUnit.FRACTION ? 100 : 1);
		require(ToleranceMath.isInRange(area, 0, 100));

		OptionalDouble confidence = OptionalDouble.empty();
		if (target.has("conf")) {
			double score = number(target, "conf");
			require(ToleranceMath.isInRange(score, 0, 1));
			confidence = OptionalDouble.of(score);
		}
		return new RawObjectDetection(
			id,
			confidence,
			toRobotRadians(-yaw),
			toRobotRadians(profile.verticalAngle() == VerticalAngle.POSITIVE_DOWN ? -pitch : pitch),
			area,
			boundingBox(target.get("pts"), profile),
			Optional.ofNullable(label).map(JsonNode::textValue)
		);
	}

	private static long counter(JsonNode object, String field) {
		var value = object.path(field);
		require(value.isIntegralNumber() && value.canConvertToLong() && value.longValue() >= 0);
		return value.longValue();
	}

	private static int index(JsonNode object, String field) {
		// Some numeric fields are serialized as doubles. Never round a fractional ID to a different class.
		var value = object.path(field);
		require(value.canConvertToExactIntegral() && value.canConvertToInt() && value.intValue() >= 0);
		return value.intValue();
	}

	private static double number(JsonNode target, String field) {
		var value = target.path(field);
		require(value.isNumber());
		return value.doubleValue();
	}

	private static double toRobotRadians(double degrees) {
		return degrees == 0 ? 0 : Math.toRadians(degrees);
	}

	private static Optional<BoundingBox> boundingBox(JsonNode points, Profile profile) {
		if (points == null || points.isArray() && points.isEmpty()) {
			return Optional.empty();
		}
		require(points.isArray() && (points.size() == 4 || points.size() == 8));
		double left = profile.imageWidthPixels();
		double top = profile.imageHeightPixels();
		double right = 0;
		double bottom = 0;
		boolean paired = points.size() == 4;
		CornerOrigin origin = profile.corners();
		for (int i = 0; i < 4; i++) {
			JsonNode pair = paired ? points.get(i) : points;
			require(!paired || pair.isArray() && pair.size() == 2);
			int index = paired ? 0 : 2 * i;
			require(pair.get(index).isNumber() && pair.get(index + 1).isNumber());
			double x = pair.get(index).doubleValue();
			double y = pair.get(index + 1).doubleValue();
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
