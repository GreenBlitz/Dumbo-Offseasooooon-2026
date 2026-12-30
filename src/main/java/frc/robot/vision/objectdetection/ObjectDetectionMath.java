package frc.robot.vision.objectdetection;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.DetectedObjectType;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.FieldMath;

import java.util.Optional;
import java.util.function.ToDoubleFunction;

public final class ObjectDetectionMath {

	public static final IndependentDepth RAY_PLANE = ObjectDetectionMath::rayPlane;
	private static final double PARALLEL_TOLERANCE = 1e-6;

	private ObjectDetectionMath() {}

	/** Existing Limelight color target calculation, in the original crosshair convention. */
	public static DetectedObjectObservation getDetectedObjectObservation(
		Pose3d cameraPose,
		DetectedObjectType objectType,
		Angle2d objectToCrosshairYawOffset,
		Angle2d objectToCrosshairPitchOffset,
		double timestampSeconds
	) {
		double height = objectType.getCenterHeightFromFloorMeters() - cameraPose.getZ();
		Angle2d pitch = objectToCrosshairPitchOffset.plus(Angle2d.fromRadians(cameraPose.getRotation().getY()));
		double x = height / pitch.getTan();
		double y = objectToCrosshairYawOffset.unaryMinus().getTan() * Math.hypot(x, height);
		Translation2d position = FieldMath.getTranslationRelativeToZero(cameraPose.toPose2d(), new Translation2d(x, y));
		return new DetectedObjectObservation(objectType, position, timestampSeconds);
	}

	/** A calculator must declare whether depth depends on the box used by the physical-width filter. */
	public interface PositionCalculator {

		Optional<Translation3d> calculate(Pose3d camera, DetectedObjectType type, RawObjectDetection detection);

		/** Evaluate width noise on a measured box. Custom width-based calculators can override the sampling model. */
		default Optional<Translation3d> calculateWithWidthOffset(Pose3d camera, DetectedObjectType type, RawObjectDetection raw, double offset) {
			return calculate(camera, type, raw.withOffsets(0, 0, offset));
		}

		boolean usesTargetWidth();

		void validateResolution(int width, int height);

	}

	/** Only use this for methods that measure depth independently of the detected width. */
	@FunctionalInterface
	public interface IndependentDepth extends PositionCalculator {

		@Override
		default boolean usesTargetWidth() {
			return false;
		}

		@Override
		default void validateResolution(int width, int height) {}

	}

	/** Intersect a robot-relative camera ray with the horizontal plane through the target center. */
	public static Optional<Translation3d> rayPlane(Pose3d camera, DetectedObjectType type, RawObjectDetection detection) {
		double height = type.centerHeightFromFloorMeters() - camera.getZ();
		return project(camera, detection, ray -> Math.abs(ray.getZ()) <= PARALLEL_TOLERANCE * ray.getNorm() ? Double.NaN : height / ray.getZ());
	}

	/** Both ranging methods use the same 3D ray. Its forward component is one in the camera frame. */
	private static Optional<Translation3d> project(Pose3d camera, RawObjectDetection detection, ToDoubleFunction<Translation3d> depthMeters) {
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

	/** Requires a known front-facing width and intrinsics for the actual cropped image. */
	public record ApparentSize(double focalLengthXPixels, int imageWidth, int imageHeight, double minimumWidthPixels)
		implements
			PositionCalculator {

		public ApparentSize {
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
		public boolean usesTargetWidth() {
			return true;
		}

		@Override
		public void validateResolution(int width, int height) {
			if (imageWidth != width || imageHeight != height) {
				throw new IllegalArgumentException("Apparent-size calibration must match the detector image resolution");
			}
		}

		@Override
		public Optional<Translation3d> calculate(Pose3d camera, DetectedObjectType type, RawObjectDetection detection) {
			return calculateWithWidthOffset(camera, type, detection, 0);
		}

		@Override
		public Optional<Translation3d> calculateWithWidthOffset(
			Pose3d camera,
			DetectedObjectType type,
			RawObjectDetection detection,
			double offset
		) {
			if (type.widthMeters().isEmpty() || detection.boundingBox().isEmpty()) {
				return Optional.empty();
			}
			// The observed box determines visibility. Only the depth estimate varies with width noise.
			var box = detection.boundingBox().get();
			if (!box.isValid() || box.isClipped(imageWidth, imageHeight) || box.widthPixels() < minimumWidthPixels) {
				return Optional.empty();
			}
			double depth = focalLengthXPixels * type.widthMeters().getAsDouble() / (box.widthPixels() + offset);
			return project(camera, detection, ray -> depth);
		}

	}

}
