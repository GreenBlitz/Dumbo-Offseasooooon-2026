package frc.robot.vision.objectdetection.configuration;

import edu.wpi.first.math.geometry.Pose3d;
import frc.robot.vision.objectdetection.calculations.ApparentSizePositionCalculator;
import frc.robot.vision.objectdetection.calculations.ObjectDetectionUncertainty;
import frc.robot.vision.objectdetection.calculations.RayPlanePositionCalculator;
import frc.robot.vision.objectdetection.filters.BoundingBoxFilter;
import frc.robot.vision.objectdetection.filters.ObjectDetectionFilters;
import frc.robot.vision.objectdetection.interfaces.ObjectPositionCalculator;

import java.util.Objects;
import java.util.Optional;
import java.util.function.DoubleFunction;

public record ObjectDetectionConfig(
	Limits limits,
	ObjectModelConfig model,
	DoubleFunction<Optional<Pose3d>> mountAt,
	ObjectPositionCalculator calculator,
	ObjectDetectionFilters filters,
	Optional<ObjectDetectionUncertainty> uncertainty,
	Mode mode
) {

	public enum Mode {
		INDIVIDUAL,
		CLUSTER
	}

	public record Limits(int expectedPipelineIndex, double maximumAgeSeconds, int maximumDetections) {

		public Limits {
			if (expectedPipelineIndex < 0 || !Double.isFinite(maximumAgeSeconds) || maximumAgeSeconds <= 0 || maximumDetections <= 0) {
				throw new IllegalArgumentException("Invalid object detection pipeline, maximum age or count");
			}
		}

	}

	public ObjectDetectionConfig(Limits limits, ObjectModelConfig model, Pose3d camera, ObjectDetectionFilters filters) {
		this(limits, model, fixedMount(camera), new RayPlanePositionCalculator(), filters, Optional.empty(), Mode.INDIVIDUAL);
	}

	public ObjectDetectionConfig {
		Objects.requireNonNull(limits);
		Objects.requireNonNull(model);
		Objects.requireNonNull(mountAt);
		Objects.requireNonNull(calculator);
		Objects.requireNonNull(filters);
		Objects.requireNonNull(uncertainty);
		Objects.requireNonNull(mode);
		if (filters.maximumErrorMeters().isPresent() && uncertainty.isEmpty()) {
			throw new IllegalArgumentException("An error limit requires measured uncertainty");
		}
		boolean depthFromWidth = calculator instanceof ApparentSizePositionCalculator;
		filters.typeLimits().forEach((type, thresholds) -> {
			if (!model.classMapping().containsValue(type)) {
				throw new IllegalArgumentException("Filter type missing from model " + type.name());
			}
			var box = thresholds.box();
			if (mode == Mode.CLUSTER && box.isPresent()) {
				throw new IllegalArgumentException("Individual box filters cannot be used for clusters");
			}
			if (box.flatMap(BoundingBoxFilter::widthCheck).isPresent() && (type.widthMeters().isEmpty() || depthFromWidth)) {
				throw new IllegalArgumentException("Width validation requires a known width and independent depth for " + type.name());
			}
		});
		if (mode == Mode.INDIVIDUAL && depthFromWidth) {
			if (model.classMapping().values().stream().anyMatch(type -> type.widthMeters().isEmpty())) {
				throw new IllegalArgumentException("Apparent size requires a known width for every class");
			}
			if (uncertainty.isPresent() && uncertainty.get().widthPixels() == 0) {
				throw new IllegalArgumentException("Apparent size requires measured width uncertainty");
			}
		}
	}

	public void validateResolution(int width, int height) {
		if (calculator instanceof ApparentSizePositionCalculator size && (size.imageWidth() != width || size.imageHeight() != height)) {
			throw new IllegalArgumentException("Apparent-size calibration must match the detector image resolution");
		}
		for (var limits : filters.typeLimits().values()) {
			limits.box().ifPresent(box -> {
				if (box.imageWidth() != width || box.imageHeight() != height) {
					throw new IllegalArgumentException("Box calibration must match the detector image resolution");
				}
			});
		}
	}

	public static DoubleFunction<Optional<Pose3d>> fixedMount(Pose3d camera) {
		if (!Double.isFinite(camera.getTranslation().getNorm()) || !Double.isFinite(camera.getRotation().getQuaternion().norm())) {
			throw new IllegalArgumentException("Non-finite camera mount");
		}
		return timestamp -> Optional.of(camera);
	}

}
