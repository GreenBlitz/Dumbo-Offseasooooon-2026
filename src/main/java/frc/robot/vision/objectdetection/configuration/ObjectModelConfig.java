package frc.robot.vision.objectdetection.configuration;

import frc.robot.vision.DetectedObjectType;

import java.util.Map;
import java.util.Optional;

public record ObjectModelConfig(
	String modelName,
	Map<Integer, DetectedObjectType> classMapping,
	double minimumConfidence,
	boolean requireConfidence,
	Map<Integer, String> expectedLabels,
	boolean requireLabel
) {

	public ObjectModelConfig(
		String modelName,
		Map<Integer, DetectedObjectType> classMapping,
		double minimumConfidence,
		boolean requireConfidence
	) {
		this(modelName, classMapping, minimumConfidence, requireConfidence, Map.of(), false);
	}

	public ObjectModelConfig {
		classMapping = Map.copyOf(classMapping);
		expectedLabels = Map.copyOf(expectedLabels);
		if (!classMapping.keySet().containsAll(expectedLabels.keySet()) || expectedLabels.values().stream().anyMatch(String::isBlank)) {
			throw new IllegalArgumentException("Invalid model labels for " + modelName);
		}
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

	/** Use an explicit model label when the detector's vocabulary differs from the season type names. */
	public String expectedLabel(int classID) {
		return expectedLabels.getOrDefault(classID, classMapping.get(classID).name());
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
