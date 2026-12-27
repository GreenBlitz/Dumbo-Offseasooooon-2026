package frc.robot.vision.objectdetection.configuration;

import frc.robot.vision.DetectedObjectType;

import java.util.Map;
import java.util.Optional;

public record ObjectModelConfig(
	String modelName,
	Map<Integer, DetectedObjectType> classMapping,
	double minimumConfidence,
	boolean requireConfidence
) {

	public ObjectModelConfig {
		classMapping = Map.copyOf(classMapping);
		if (
			modelName == null
				|| modelName.isBlank()
				|| classMapping.isEmpty()
				|| classMapping.keySet().stream().anyMatch(id -> id < 0)
				|| !Double.isFinite(minimumConfidence)
				|| minimumConfidence < 0
				|| minimumConfidence > 1
		) {
			throw new IllegalArgumentException("Invalid model, label map or confidence limit for " + modelName);
		}
		for (DetectedObjectType type : classMapping.values()) {
			validateType(classMapping.values(), type);
		}
	}

	public Optional<DetectedObjectType> getByName(String name) {
		return classMapping.values().stream().filter(type -> type.name().equals(name)).findFirst();
	}

	public static void validateType(Iterable<DetectedObjectType> definitions, DetectedObjectType type) {
		for (DetectedObjectType defined : definitions) {
			if (defined.name().equals(type.name()) && !defined.equals(type)) {
				throw new IllegalArgumentException("Inconsistent physical properties for " + type.name());
			}
		}
	}

}
