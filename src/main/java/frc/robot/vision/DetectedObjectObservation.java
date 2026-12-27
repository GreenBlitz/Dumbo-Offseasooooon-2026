package frc.robot.vision;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.DetectionKey;
import frc.robot.vision.objectdetection.RawObjectDetection.BoundingBox;

import java.util.Optional;
import java.util.OptionalDouble;

/** Position in the robot axes at capture time. Error is the estimated horizontal standard deviation. */
public record DetectedObjectObservation(
	DetectedObjectType type,
	Translation3d robotRelativeObjectTranslation,
	double timestampSeconds,
	DetectionKey key,
	OptionalDouble confidence,
	double areaPercentage,
	Optional<BoundingBox> boundingBox,
	OptionalDouble positionErrorMeters
) {

	public DetectedObjectObservation() {
		this(null, Translation3d.kZero, 0);
	}

	public DetectedObjectObservation(DetectedObjectType type, Translation3d translation, double timestampSeconds) {
		this(
			type,
			translation,
			timestampSeconds,
			new DetectionKey("", -1, -1, -1),
			OptionalDouble.empty(),
			0,
			Optional.empty(),
			OptionalDouble.empty()
		);
	}

	public DetectedObjectObservation(DetectedObjectType type, Translation2d translation, double timestampSeconds) {
		this(type, new Translation3d(translation.getX(), translation.getY(), type.getCenterHeightFromFloorMeters()), timestampSeconds);
	}

}
