package frc.robot.vision.cameras.limelight;

import com.fasterxml.jackson.annotation.JsonProperty;
import com.fasterxml.jackson.core.JsonParser;
import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.DeserializationFeature;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.MapperFeature;
import com.fasterxml.jackson.databind.json.JsonMapper;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.AreaUnit;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.CornerOrigin;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.Profile;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.VerticalAngle;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO.InputStatus;
import frc.robot.vision.objectdetection.observations.BoundingBox;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;
import frc.utils.Conversions;
import frc.utils.math.ToleranceMath;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;

/** Only fields belonging to this exposure. Never fill gaps from other NT topics. */
final class LimelightDetectorJsonDecoder {

	private static final JsonMapper MAPPER = JsonMapper.builder()
		.disable(DeserializationFeature.FAIL_ON_UNKNOWN_PROPERTIES, DeserializationFeature.ACCEPT_FLOAT_AS_INT)
		.disable(MapperFeature.ALLOW_COERCION_OF_SCALARS)
		.enable(DeserializationFeature.FAIL_ON_TRAILING_TOKENS, DeserializationFeature.FAIL_ON_NULL_FOR_PRIMITIVES)
		.enable(JsonParser.Feature.STRICT_DUPLICATE_DETECTION)
		.build();

	private record JsonFrame(
		@JsonProperty("pID") Integer pipeline,
		@JsonProperty("pTYPE") JsonNode type,
		Long fidx,
		Long ts_us,
		Double cl,
		Double tl,
		Integer v,
		@JsonProperty("Detector") List<JsonNode> targets
	) {}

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

		boolean couldBeRestartAfter(DecodeResult previous) {
			// A restarted counter can already be ahead. In that case require the full uptime to fit between publications.
			return cameraUptimeMicros < previous.cameraUptimeMicros
				&& captureSeconds() >= previous.captureSeconds()
				&& (frameID <= previous.frameID
					? bootedAfter(previous.publishMicros)
					: cameraUptimeMicros <= publishMicros - previous.publishMicros);
		}

		boolean bootedAfter(long previousMicros) {
			// Allow timing jitter across the independent camera and robot clocks.
			return cameraUptimeMicros - 1_000_000L <= publishMicros - previousMicros;
		}

	}

	private LimelightDetectorJsonDecoder() {}

	static DecodeResult decode(String payload, Profile profile) {
		return decode(payload, profile, 0);
	}

	static DecodeResult decode(String payload, Profile profile, long micros) {
		if (payload != null && payload.length() > profile.maxPayloadCharacters()) {
			return new DecodeResult(InputStatus.OVERFLOW, micros, -1, -1);
		}
		int pipeline = -1;
		long frame = -1;
		try {
			JsonFrame data = MAPPER.readValue(payload, JsonFrame.class);
			require(data != null && data.pipeline != null && data.pipeline >= 0 && data.fidx != null && data.fidx >= 0);
			pipeline = data.pipeline;
			frame = data.fidx;
			require(data.type != null && data.type.isTextual() && !data.type.textValue().isBlank());
			if (!profile.expectedPipelineType().equals(data.type.textValue())) {
				return new DecodeResult(InputStatus.WRONG_PIPELINE, micros, pipeline, frame);
			}
			require(data.ts_us != null && data.ts_us >= 0 && data.cl != null && data.cl >= 0 && data.tl != null && data.tl >= 0);
			double latency = Conversions.milliSecondsToSeconds(data.cl + data.tl);
			require(Double.isFinite(latency) && data.targets != null && data.v != null && data.v == (data.targets.isEmpty() ? 0 : 1));
			if (data.targets.size() > profile.maxDetections()) {
				return new DecodeResult(InputStatus.OVERFLOW, micros, pipeline, frame);
			}

			var detections = new ArrayList<RawObjectDetection>(data.targets.size());
			var malformed = new ArrayList<Integer>();
			for (int i = 0; i < data.targets.size(); i++) {
				try {
					detections.add(normalize(data.targets.get(i), profile));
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
				data.ts_us,
				latency,
				List.copyOf(detections),
				List.copyOf(malformed)
			);
		} catch (JsonProcessingException | IllegalArgumentException exception) {
			return new DecodeResult(InputStatus.MALFORMED, micros, pipeline, frame);
		}
	}

	private static RawObjectDetection normalize(JsonNode target, Profile profile) {
		require(target != null && target.isObject());
		var id = target.path("classID");
		require(id.isIntegralNumber() && id.canConvertToInt() && id.intValue() >= 0);
		var label = target.get("class");
		require(label == null || label.isTextual() && !label.textValue().isBlank());

		double yaw = number(target, "tx_nocross");
		double pitch = number(target, "ty_nocross");
		require(Math.abs(yaw) < 90 && Math.abs(pitch) < 90);
		var convention = profile.convention();
		double area = number(target, "ta") * (convention.area() == AreaUnit.FRACTION ? 100 : 1);
		require(ToleranceMath.isInRange(area, 0, 100));

		OptionalDouble confidence = OptionalDouble.empty();
		if (target.has("conf")) {
			double score = number(target, "conf");
			require(ToleranceMath.isInRange(score, 0, 1));
			confidence = OptionalDouble.of(score);
		}
		return new RawObjectDetection(
			id.intValue(),
			confidence,
			toRobotRadians(-yaw),
			toRobotRadians(convention.verticalAngle() == VerticalAngle.POSITIVE_DOWN ? -pitch : pitch),
			area,
			boundingBox(target.get("pts"), profile),
			Optional.ofNullable(label).map(JsonNode::textValue)
		);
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
		for (int i = 0; i < 4; i++) {
			boolean paired = points.size() == 4;
			JsonNode pair = paired ? points.get(i) : points;
			require(!paired || pair.isArray() && pair.size() == 2);
			int index = paired ? 0 : 2 * i;
			require(pair.get(index).isNumber() && pair.get(index + 1).isNumber());
			double x = pair.get(index).doubleValue();
			double y = pair.get(index + 1).doubleValue();
			CornerOrigin origin = profile.convention().corners();
			if (origin != CornerOrigin.TOP_LEFT) {
				x += profile.imageWidthPixels() / 2.0;
				y = profile.imageHeightPixels() / 2.0 + (origin == CornerOrigin.CENTER_RIGHT_UP ? -y : y);
			}
			require(ToleranceMath.isInRange(x, 0, profile.imageWidthPixels()) && ToleranceMath.isInRange(y, 0, profile.imageHeightPixels()));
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
