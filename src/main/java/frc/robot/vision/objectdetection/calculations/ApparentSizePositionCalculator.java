package frc.robot.vision.objectdetection.calculations;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.interfaces.ObjectPositionCalculator;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.Optional;

/** Requires a known front-facing width and intrinsics for the actual cropped image. */
public record ApparentSizePositionCalculator(double focalLengthXPixels, int imageWidth, int imageHeight, double minimumWidthPixels)
	implements
		ObjectPositionCalculator {

	public ApparentSizePositionCalculator {
		if (
			!Double.isFinite(focalLengthXPixels)
				|| focalLengthXPixels <= 0
				|| imageWidth <= 0
				|| imageHeight <= 0
				|| !Double.isFinite(minimumWidthPixels)
				|| minimumWidthPixels <= 0
				|| minimumWidthPixels >= imageWidth
		) {
			throw new IllegalArgumentException("Invalid apparent-size calibration");
		}
	}

	@Override
	public Optional<Translation3d> calculate(Pose3d camera, DetectedObjectType type, RawObjectDetection detection) {
		if (type.widthMeters().isEmpty() || detection.boundingBox().isEmpty()) {
			return Optional.empty();
		}
		var box = detection.boundingBox().get();
		if (!box.isValid() || box.isClipped(imageWidth, imageHeight) || box.widthPixels() < minimumWidthPixels) {
			return Optional.empty();
		}
		double depth = focalLengthXPixels * type.widthMeters().getAsDouble() / box.widthPixels();
		return ObjectDetectionMath.robotRay(camera, detection).flatMap(ray -> ObjectDetectionMath.project(camera, ray, depth));
	}

}
