package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.DetectedObjectType;
import frc.utils.angle2d.Angle2d;

import java.util.Optional;

public class ObjectDetectionMath {

	public static DetectedObjectObservation getDetectedObjectObservation(
		Pose3d cameraPose,
		DetectedObjectType objectType,
		Angle2d objectToCrosshairYawOffset,
		Angle2d objectToCrosshairPitchOffset,
		double timestampSeconds
	) {
		return projectToHeight(cameraPose, objectType.getCenterHeightFromFloorMeters(), objectToCrosshairYawOffset, objectToCrosshairPitchOffset)
			.map(position -> new DetectedObjectObservation(objectType, position, timestampSeconds))
			.orElseGet(DetectedObjectObservation::new);
	}

	static Optional<Translation3d> projectToHeight(Pose3d cameraPose, double heightMeters, Angle2d yawOffset, Angle2d pitchOffset) {
		Pose3d mount = LimelightMount.convertCoordinates(cameraPose);
		// txnc is positive to the right. Rotate the entire viewing ray so a rolling or pitching mount moves both axes.
		Translation3d ray = new Translation3d(1, -yawOffset.getTan(), pitchOffset.getTan()).rotateBy(mount.getRotation());
		if (Math.abs(ray.getZ()) < 1e-9) {
			return Optional.empty();
		}

		double scale = (heightMeters - mount.getZ()) / ray.getZ();
		if (!Double.isFinite(scale) || scale <= 0) {
			return Optional.empty();
		}
		return Optional.of(mount.getTranslation().plus(ray.times(scale)));
	}

}
