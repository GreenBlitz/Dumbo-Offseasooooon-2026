package frc.robot.vision.objectdetection.filters;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.configuration.ObjectModelConfig;
import frc.robot.vision.objectdetection.observations.ObjectBearing;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.Predicate;

import static frc.robot.vision.objectdetection.filters.DetectionRejectionReason.*;

public record ObjectDetectionFilters(
	double minimumAreaPercentage,
	double maximumRangeMeters,
	Predicate<Translation3d> excluded,
	OptionalDouble maximumErrorMeters,
	Map<DetectedObjectType, TypeLimits> typeLimits
) {

	/** Override these three thresholds for one semantic type. Confidence presence remains a model policy. */
	public record TypeLimits(
		double minimumConfidence,
		double minimumAreaPercentage,
		double maximumRangeMeters,
		Optional<BoundingBoxFilter> box
	) {

		public TypeLimits {
			Objects.requireNonNull(box);
			validateLimits(minimumAreaPercentage, maximumRangeMeters);
			if (!Double.isFinite(minimumConfidence) || minimumConfidence < 0 || minimumConfidence > 1) {
				throw new IllegalArgumentException("Invalid confidence threshold");
			}
		}

	}

	public ObjectDetectionFilters(
		double minimumAreaPercentage,
		double maximumRangeMeters,
		Predicate<Translation3d> excluded,
		OptionalDouble maximumErrorMeters
	) {
		this(minimumAreaPercentage, maximumRangeMeters, excluded, maximumErrorMeters, Map.of());
	}

	public ObjectDetectionFilters(double minimumAreaPercentage, double maximumRangeMeters) {
		this(minimumAreaPercentage, maximumRangeMeters, position -> false, OptionalDouble.empty());
	}

	public ObjectDetectionFilters {
		Objects.requireNonNull(excluded);
		typeLimits = Map.copyOf(typeLimits);
		validateLimits(minimumAreaPercentage, maximumRangeMeters);
		if (maximumErrorMeters.isPresent() && (!Double.isFinite(maximumErrorMeters.getAsDouble()) || maximumErrorMeters.getAsDouble() <= 0)) {
			throw new IllegalArgumentException("Invalid object position error threshold");
		}
	}

	private static void validateLimits(double minimumAreaPercentage, double maximumRangeMeters) {
		if (
			!Double.isFinite(minimumAreaPercentage)
				|| minimumAreaPercentage < 0
				|| minimumAreaPercentage > 100
				|| !Double.isFinite(maximumRangeMeters)
				|| maximumRangeMeters <= 0
		) {
			throw new IllegalArgumentException("Invalid object detection filters");
		}
	}

	public Optional<DetectionRejectionReason> checkRaw(RawObjectDetection raw, ObjectModelConfig model) {
		if (!model.classMapping().containsKey(raw.classID())) {
			return Optional.of(UNKNOWN_CLASS);
		}
		var limits = typeLimits.get(model.classMapping().get(raw.classID()));
		if (raw.label().isEmpty() && model.requireLabel()) {
			return Optional.of(MISSING_LABEL);
		}
		if (raw.label().isPresent() && !raw.label().get().equals(model.expectedLabel(raw.classID()))) {
			return Optional.of(LABEL_MISMATCH);
		}
		if (!validAngle(raw.yawRadians()) || !validAngle(raw.pitchRadians())) {
			return Optional.of(INVALID_ANGLES);
		}
		if (raw.confidence().isEmpty() && model.requireConfidence()) {
			return Optional.of(MISSING_CONFIDENCE);
		}
		if (raw.confidence().isPresent()) {
			double score = raw.confidence().getAsDouble();
			if (!Double.isFinite(score) || score < 0 || score > 1) {
				return Optional.of(INVALID_CONFIDENCE);
			}
			if (score < (limits == null ? model.minimumConfidence() : limits.minimumConfidence())) {
				return Optional.of(LOW_CONFIDENCE);
			}
		}
		if (!Double.isFinite(raw.areaPercentage()) || raw.areaPercentage() < 0 || raw.areaPercentage() > 100) {
			return Optional.of(INVALID_AREA);
		}
		if (raw.areaPercentage() < (limits == null ? minimumAreaPercentage : limits.minimumAreaPercentage())) {
			return Optional.of(SMALL_AREA);
		}
		if (raw.boundingBox().isPresent() && !raw.boundingBox().get().isValid()) {
			return Optional.of(INVALID_BOX);
		}
		return limits == null ? Optional.empty() : limits.box().flatMap(filter -> filter.check(raw.boundingBox()));
	}

	public Optional<DetectionRejectionReason> checkPosition(
		Pose3d camera,
		ObjectBearing bearing,
		Translation3d position,
		OptionalDouble errorMeters
	) {
		var limits = typeLimits.get(bearing.type());
		if (limits == null) {
			return checkPosition(position, errorMeters);
		}
		return checkPosition(position, errorMeters, limits.maximumRangeMeters())
			.or(() -> limits.box().flatMap(filter -> filter.checkWidth(camera, bearing, position)));
	}

	public Optional<DetectionRejectionReason> checkPosition(Translation3d position, OptionalDouble errorMeters) {
		return checkPosition(position, errorMeters, maximumRangeMeters);
	}

	private Optional<DetectionRejectionReason> checkPosition(Translation3d position, OptionalDouble errorMeters, double rangeMeters) {
		if (!Double.isFinite(position.getNorm())) {
			return Optional.of(INVALID_GEOMETRY);
		}
		if (position.toTranslation2d().getNorm() > rangeMeters) {
			return Optional.of(OUT_OF_RANGE);
		}
		if (excluded.test(position)) {
			return Optional.of(EXCLUDED_POSITION);
		}
		if (maximumErrorMeters.isPresent()) {
			if (errorMeters.isEmpty()) {
				return Optional.of(UNKNOWN_UNCERTAINTY);
			}
			if (errorMeters.getAsDouble() > maximumErrorMeters.getAsDouble()) {
				return Optional.of(HIGH_UNCERTAINTY);
			}
		}
		return Optional.empty();
	}

	private static boolean validAngle(double radians) {
		return Math.abs(radians) < Math.PI / 2;
	}

}
