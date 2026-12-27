package frc.robot.vision.objectdetection.configuration;

import edu.wpi.first.math.geometry.Pose3d;
import frc.robot.vision.objectdetection.calculations.ApparentSizePositionCalculator;
import frc.robot.vision.objectdetection.calculations.ObjectDetectionUncertainty;
import frc.robot.vision.objectdetection.calculations.RayPlanePositionCalculator;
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
		if (mode == Mode.INDIVIDUAL && calculator instanceof ApparentSizePositionCalculator) {
			if (model.classMapping().values().stream().anyMatch(type -> type.widthMeters().isEmpty())) {
				throw new IllegalArgumentException("Apparent size requires a known width for every class");
			}
			if (uncertainty.isPresent() && uncertainty.get().widthPixels() == 0) {
				throw new IllegalArgumentException("Apparent size requires measured width uncertainty");
			}
		}
	}

	public static DoubleFunction<Optional<Pose3d>> fixedMount(Pose3d camera) {
		if (!Double.isFinite(camera.getTranslation().getNorm()) || !Double.isFinite(camera.getRotation().getQuaternion().norm())) {
			throw new IllegalArgumentException("Non-finite camera mount");
		}
		return timestamp -> Optional.of(camera);
	}

}
