package frc.robot.vision.objectdetection.tracking;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.DetectionKey;

import java.util.List;

/** Confirmed estimate in the current robot axes. Velocity is ground velocity expressed in those axes. */
public record TrackedObject(
	int id,
	DetectedObjectType type,
	Translation2d robotRelativePosition,
	Translation2d velocityMetersPerSecond,
	double lastSeenSeconds,
	int hits,
	List<DetectionKey> evidence
) {

	public TrackedObject {
		evidence = List.copyOf(evidence);
	}

}
