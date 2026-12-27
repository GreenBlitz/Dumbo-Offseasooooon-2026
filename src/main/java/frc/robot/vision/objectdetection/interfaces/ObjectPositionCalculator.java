package frc.robot.vision.objectdetection.interfaces;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.Optional;
import java.util.function.ToDoubleFunction;

@FunctionalInterface
public interface ObjectPositionCalculator {

	Optional<Translation3d> calculate(Pose3d robotRelativeCamera, DetectedObjectType type, RawObjectDetection detection);

	/** Both ranging methods use the same 3D ray. Its forward component is one in the camera frame. */
	static Optional<Translation3d> project(Pose3d camera, RawObjectDetection detection, ToDoubleFunction<Translation3d> depthMeters) {
		if (!detection.hasValidAngles()) {
			return Optional.empty();
		}
		var ray = new Translation3d(1, Math.tan(detection.yawRadians()), Math.tan(detection.pitchRadians())).rotateBy(camera.getRotation());
		double depth = depthMeters.applyAsDouble(ray);
		if (!Double.isFinite(depth) || depth <= 0) {
			return Optional.empty();
		}
		var position = camera.getTranslation().plus(ray.times(depth));
		return Double.isFinite(position.getNorm()) ? Optional.of(position) : Optional.empty();
	}

}
