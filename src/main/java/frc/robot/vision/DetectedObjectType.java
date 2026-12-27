package frc.robot.vision;

import java.util.OptionalDouble;

/** Season-defined physical properties shared by all models that recognize this object. */
public record DetectedObjectType(String name, double centerHeightFromFloorMeters, OptionalDouble widthMeters) {

	public DetectedObjectType(String name, double centerHeightFromFloorMeters) {
		this(name, centerHeightFromFloorMeters, OptionalDouble.empty());
	}

	public DetectedObjectType {
		if (
			name == null
				|| name.isBlank()
				|| !Double.isFinite(centerHeightFromFloorMeters)
				|| centerHeightFromFloorMeters < 0
				|| widthMeters == null
				|| widthMeters.isPresent() && (!Double.isFinite(widthMeters.getAsDouble()) || widthMeters.getAsDouble() <= 0)
		) {
			throw new IllegalArgumentException("Invalid physical properties for " + name);
		}
	}

	public String getName() {
		return name;
	}

	public double getCenterHeightFromFloorMeters() {
		return centerHeightFromFloorMeters;
	}

}
