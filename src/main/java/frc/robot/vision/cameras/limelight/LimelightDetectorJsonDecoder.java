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

	private record JsonDetection(
		Integer classID,
		@JsonProperty("class") JsonNode label,
		Double tx_nocross,
		Double ty_nocross,
		Double ta,
		JsonNode conf,
		JsonNode pts
	) {}

	record DecodeResult(
		InputStatus status,
		int pipelineIndex,
		long frameID,
		long cameraUptimeMicros,
		double latencySeconds,
		List<RawObjectDetection> detections,
		List<Integer> malformedIndices
	) {

		private DecodeResult(InputStatus status, int pipeline, long frame) {
			this(status, pipeline, frame, -1, 0, List.of(), List.of());
		}

	}

	private LimelightDetectorJsonDecoder() {}

	static DecodeResult decode(String payload, Profile profile) {
		if (payload != null && payload.length() > profile.maxPayloadCharacters()) {
			return new DecodeResult(InputStatus.OVERFLOW, -1, -1);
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
				return new DecodeResult(InputStatus.WRONG_PIPELINE, pipeline, frame);
			}
			require(data.ts_us != null && data.ts_us >= 0 && data.cl != null && data.cl >= 0 && data.tl != null && data.tl >= 0);
			double latency = Conversions.milliSecondsToSeconds(data.cl + data.tl);
			require(Double.isFinite(latency) && data.targets != null && data.v != null && data.v == (data.targets.isEmpty() ? 0 : 1));
			if (data.targets.size() > profile.maxDetections()) {
				return new DecodeResult(InputStatus.OVERFLOW, pipeline, frame);
			}

			var detections = new ArrayList<RawObjectDetection>(data.targets.size());
			var malformed = new ArrayList<Integer>();
			for (int i = 0; i < data.targets.size(); i++) {
				try {
					detections.add(normalize(MAPPER.treeToValue(data.targets.get(i), JsonDetection.class), profile));
				} catch (JsonProcessingException | IllegalArgumentException exception) {
					malformed.add(i);
				}
			}
			// A broken list must never look like a camera reporting a clear scene.
			require(!detections.isEmpty() || malformed.isEmpty());
			return new DecodeResult(InputStatus.FRAME, pipeline, frame, data.ts_us, latency, List.copyOf(detections), List.copyOf(malformed));
		} catch (JsonProcessingException | IllegalArgumentException exception) {
			return new DecodeResult(InputStatus.MALFORMED, pipeline, frame);
		}
	}

	private static RawObjectDetection normalize(JsonDetection target, Profile profile) {
		require(target != null && target.classID != null && target.classID >= 0);
		require(target.tx_nocross != null && Math.abs(target.tx_nocross) < 90 && target.ty_nocross != null && Math.abs(target.ty_nocross) < 90);
		var convention = profile.convention();
		require(target.ta != null && target.ta >= 0);
		double area = convention.area() == AreaUnit.FRACTION ? target.ta * 100 : target.ta;
		require(area <= 100);
		require(target.label == null || target.label.isTextual() && !target.label.textValue().isBlank());
		OptionalDouble confidence = OptionalDouble.empty();
		if (target.conf != null) {
			require(target.conf.isNumber() && target.conf.doubleValue() >= 0 && target.conf.doubleValue() <= 1);
			confidence = OptionalDouble.of(target.conf.doubleValue());
		}
		return new RawObjectDetection(
			target.classID,
			confidence,
			toRobotRadians(-target.tx_nocross),
			toRobotRadians(convention.verticalAngle() == VerticalAngle.POSITIVE_DOWN ? -target.ty_nocross : target.ty_nocross),
			area,
			boundingBox(target.pts, profile),
			Optional.ofNullable(target.label).map(JsonNode::textValue)
		);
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
			require(x >= 0 && x <= profile.imageWidthPixels() && y >= 0 && y <= profile.imageHeightPixels());
			left = Math.min(left, x);
			right = Math.max(right, x);
			top = Math.min(top, y);
			bottom = Math.max(bottom, y);
		}
		require(right > left && bottom > top);
		return Optional.of(new BoundingBox((left + right) / 2, (top + bottom) / 2, right - left, bottom - top));
	}

	private static void require(boolean valid) {
		if (!valid) {
			throw new IllegalArgumentException("Malformed Limelight detector publication");
		}
	}

}
