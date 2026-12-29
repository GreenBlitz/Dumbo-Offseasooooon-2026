package frc.robot.vision.objectdetection;

import frc.robot.vision.DetectedObjectType;
import frc.utils.math.ToleranceMath;

import java.util.HashMap;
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

	public ObjectModelConfig(String modelName, Map<Integer, DetectedObjectType> classMapping) {
		this(modelName, classMapping, 0, false, Map.of(), false);
	}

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
		if (!classMapping.keySet().containsAll(expectedLabels.keySet()) || expectedLabels.values().stream().anyMatch(String::isBlank)) {
			throw new IllegalArgumentException("Invalid model labels for " + modelName);
		}
		if (modelName == null || modelName.isBlank() || !ToleranceMath.isInRange(minimumConfidence, 0, 1)) {
			throw new IllegalArgumentException("Invalid model or confidence limit for " + modelName);
		}
		if (classMapping.isEmpty() || classMapping.keySet().stream().anyMatch(id -> id < 0)) {
			throw new IllegalArgumentException("Invalid class mapping for " + modelName);
		}
		mergeTypes(Map.of(), classMapping.values());
		// A model can override the training label for any class, including aliases of one physical type.
		var labels = new HashMap<>(expectedLabels);
		classMapping.forEach((id, type) -> labels.putIfAbsent(id, type.name()));
		expectedLabels = Map.copyOf(labels);
	}

	public Optional<DetectedObjectType> getByName(String name) {
		return classMapping.values().stream().filter(type -> type.name().equals(name)).findFirst();
	}

	/** Check names before opening a camera without reserving types for a camera that fails to start. */
	public static Map<String, DetectedObjectType> mergeTypes(Map<String, DetectedObjectType> existing, Iterable<DetectedObjectType> additions) {
		var types = new HashMap<>(existing);
		for (var type : additions) {
			var previous = types.putIfAbsent(type.name(), type);
			if (previous != null && !previous.equals(type)) {
				throw new IllegalArgumentException("Inconsistent physical properties for " + type.name());
			}
		}
		return types;
	}

}
