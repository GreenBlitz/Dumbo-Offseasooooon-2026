package frc.robot.vision.objectdetection.calculations;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.Optional;

final class ObjectDetectionMath {

	private ObjectDetectionMath() {}

	/** Independent image angles give a ray with unit forward component before applying the full camera rotation. */
	static Optional<Translation3d> robotRay(Pose3d camera, RawObjectDetection detection) {
		if (Math.abs(detection.yawRadians()) >= Math.PI / 2 || Math.abs(detection.pitchRadians()) >= Math.PI / 2) {
			return Optional.empty();
		}
		var ray = new Translation3d(1, Math.tan(detection.yawRadians()), Math.tan(detection.pitchRadians())).rotateBy(camera.getRotation());
		return Double.isFinite(ray.getNorm()) ? Optional.of(ray) : Optional.empty();
	}

	static Optional<Translation3d> project(Pose3d camera, Translation3d ray, double depthMeters) {
		if (!Double.isFinite(depthMeters) || depthMeters <= 0) {
			return Optional.empty();
		}
		Translation3d position = camera.getTranslation().plus(ray.times(depthMeters));
		return Double.isFinite(position.getNorm()) ? Optional.of(position) : Optional.empty();
	}

}
