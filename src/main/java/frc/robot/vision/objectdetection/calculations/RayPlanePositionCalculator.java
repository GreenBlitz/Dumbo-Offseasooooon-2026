package frc.robot.vision.objectdetection.calculations;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.interfaces.ObjectPositionCalculator;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.Optional;

public class RayPlanePositionCalculator implements ObjectPositionCalculator {

	private static final double PARALLEL_TOLERANCE = 1e-6;

	@Override
	public Optional<Translation3d> calculate(Pose3d camera, DetectedObjectType type, RawObjectDetection detection) {
		return ObjectDetectionMath.robotRay(camera, detection).flatMap(ray -> {
			if (Math.abs(ray.getZ()) <= PARALLEL_TOLERANCE * ray.getNorm()) {
				return Optional.empty();
			}
			double scale = (type.centerHeightFromFloorMeters() - camera.getZ()) / ray.getZ();
			return ObjectDetectionMath.project(camera, ray, scale);
		});
	}

}
