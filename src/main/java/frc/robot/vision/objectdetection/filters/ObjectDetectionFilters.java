package frc.robot.vision.objectdetection.filters;

import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.objectdetection.configuration.ObjectModelConfig;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.Objects;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.Predicate;

import static frc.robot.vision.objectdetection.filters.DetectionRejectionReason.*;

public record ObjectDetectionFilters(
	double minimumAreaPercentage,
	double maximumRangeMeters,
	Predicate<Translation3d> excluded,
	OptionalDouble maximumErrorMeters
) {

	public ObjectDetectionFilters(double minimumAreaPercentage, double maximumRangeMeters) {
		this(minimumAreaPercentage, maximumRangeMeters, position -> false, OptionalDouble.empty());
	}

	public ObjectDetectionFilters {
		Objects.requireNonNull(excluded);
		if (
			!Double.isFinite(minimumAreaPercentage)
				|| minimumAreaPercentage < 0
				|| minimumAreaPercentage > 100
				|| !Double.isFinite(maximumRangeMeters)
				|| maximumRangeMeters <= 0
				|| maximumErrorMeters.isPresent()
					&& (!Double.isFinite(maximumErrorMeters.getAsDouble()) || maximumErrorMeters.getAsDouble() <= 0)
		) {
			throw new IllegalArgumentException("Invalid object detection filters");
		}
	}

	public Optional<DetectionRejectionReason> checkRaw(RawObjectDetection raw, ObjectModelConfig model) {
		if (!model.classMapping().containsKey(raw.classID())) {
			return Optional.of(UNKNOWN_CLASS);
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
			if (score < model.minimumConfidence()) {
				return Optional.of(LOW_CONFIDENCE);
			}
		}
		if (!Double.isFinite(raw.areaPercentage()) || raw.areaPercentage() < 0 || raw.areaPercentage() > 100) {
			return Optional.of(INVALID_AREA);
		}
		if (raw.areaPercentage() < minimumAreaPercentage) {
			return Optional.of(SMALL_AREA);
		}
		if (raw.boundingBox().isPresent() && !raw.boundingBox().get().isValid()) {
			return Optional.of(INVALID_BOX);
		}
		return Optional.empty();
	}

	public Optional<DetectionRejectionReason> checkPosition(Translation3d position, OptionalDouble errorMeters) {
		if (!Double.isFinite(position.getNorm())) {
			return Optional.of(INVALID_GEOMETRY);
		}
		if (position.toTranslation2d().getNorm() > maximumRangeMeters) {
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
