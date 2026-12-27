package frc.robot.vision.objectdetection.observations;

import java.util.Optional;
import java.util.OptionalDouble;

/** Principal-point angles are positive left and up. Area is a percentage of the whole image. */
public record RawObjectDetection(
	int classID,
	OptionalDouble confidence,
	double yawRadians,
	double pitchRadians,
	double areaPercentage,
	Optional<BoundingBox> boundingBox,
	Optional<String> label
) {

	public boolean hasValidAngles() {
		return Math.abs(yawRadians) < Math.PI / 2 && Math.abs(pitchRadians) < Math.PI / 2;
	}

	public RawObjectDetection(
		int classID,
		OptionalDouble confidence,
		double yawRadians,
		double pitchRadians,
		double areaPercentage,
		Optional<BoundingBox> boundingBox
	) {
		this(classID, confidence, yawRadians, pitchRadians, areaPercentage, boundingBox, Optional.empty());
	}

}
