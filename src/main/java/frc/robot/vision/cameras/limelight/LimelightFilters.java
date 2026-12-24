package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rectangle2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.constants.field.Field;
import frc.utils.Filter;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.ToleranceMath;

import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.Supplier;

public class LimelightFilters {

	public static final double DEFAULT_IN_FIELD_TOLERANCE_METERS = 0.1;
	public static final Angle2d DEFAULT_YAW_AT_ANGLE_TOLERANCE = Angle2d.fromDegrees(10);

	public static Filter detectedObjectFilter(Limelight limelight) {
		return Filter.nonFilteringFilter();
	}

	public static Filter mt1NearFloor(Limelight limelight, double maxHeightErrorMeters, Angle2d maxTilt) {
		return () -> limelight.getMT1RobotPose3d().filter(pose -> {
			var q = pose.getRotation().getQuaternion();
			double upDot = 1 - 2 * (q.getX() * q.getX() + q.getY() * q.getY());
			return Math.abs(pose.getZ()) <= maxHeightErrorMeters && upDot >= maxTilt.getCos();
		}).isPresent();
	}

	public static Filter megaTag1Filter(
		Limelight limelight,
		Function<Double, Optional<Angle2d>> wantedYawAtTimestamp,
		Supplier<Boolean> isYawCalibrated,
		double robotInFieldToleranceMeters,
		Angle2d yawAtAngleTolerance
	) {
		return megaTagFilter(
			limelight::getMT1RobotPose3d,
			() -> limelight.getMT1RawData().timestampSeconds(),
			wantedYawAtTimestamp,
			isYawCalibrated,
			robotInFieldToleranceMeters,
			yawAtAngleTolerance
		);
	}

	public static Filter megaTag2Filter(
		Limelight limelight,
		Function<Double, Optional<Angle2d>> wantedYawAtTimestamp,
		Supplier<Boolean> isYawCalibrated,
		double robotInFieldToleranceMeters,
		Angle2d yawAtAngleTolerance
	) {
		return megaTagFilter(
			limelight::getMT2RobotPose3d,
			() -> limelight.getMT2RawData().timestampSeconds(),
			wantedYawAtTimestamp,
			isYawCalibrated,
			robotInFieldToleranceMeters,
			yawAtAngleTolerance
		).and(() -> limelight.getMT2RobotPose3d().orElseThrow().getRotation().getZ() != 0);
	}

	private static Filter megaTagFilter(
		Supplier<Optional<Pose3d>> poseSupplier,
		DoubleSupplier timestamp,
		Function<Double, Optional<Angle2d>> wantedYawAtTimestamp,
		Supplier<Boolean> isYawCalibrated,
		double fieldToleranceMeters,
		Angle2d yawTolerance
	) {
		Rectangle2d field = new Rectangle2d(Translation2d.kZero, new Translation2d(Field.LENGTH_METERS, Field.WIDTH_METERS));
		return () -> poseSupplier.get().filter(pose -> {
			if (field.getDistance(pose.toPose2d().getTranslation()) >= fieldToleranceMeters) {
				return false;
			}
			Angle2d yaw = Angle2d.fromRadians(pose.getRotation().getZ());
			return !isYawCalibrated.get()
				|| wantedYawAtTimestamp.apply(timestamp.getAsDouble())
					.map(expected -> ToleranceMath.isNearWrapped(expected, yaw, yawTolerance))
					.orElse(true);
		}).isPresent();
	}

}
