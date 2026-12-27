package frc.robot.vision.objectdetection.filters;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.objectdetection.observations.BoundingBox;
import frc.robot.vision.objectdetection.observations.ObjectBearing;
import frc.utils.math.FieldMath;
import frc.utils.math.ToleranceMath;

import java.util.Objects;
import java.util.Optional;

import static frc.robot.vision.objectdetection.filters.DetectionRejectionReason.*;

/** Opt in only for individual targets with predictable shape in this calibrated camera view. */
public record BoundingBoxFilter(int imageWidth, int imageHeight, Optional<AspectRatio> aspectRatio, Optional<WidthCheck> widthCheck) {

	public record AspectRatio(double minimum, double maximum) {

		public AspectRatio {
			if (!Double.isFinite(minimum) || !Double.isFinite(maximum) || minimum <= 0 || maximum < minimum) {
				throw new IllegalArgumentException("Invalid box width to height ratio limits");
			}
		}

	}

	/** Requires a front-facing physical width and a distance measured independently of the box. */
	public record WidthCheck(double focalLengthXPixels, double toleranceMeters) {

		public WidthCheck {
			if (!Double.isFinite(focalLengthXPixels) || !Double.isFinite(toleranceMeters) || focalLengthXPixels <= 0 || toleranceMeters < 0) {
				throw new IllegalArgumentException("Invalid focal length or physical width tolerance");
			}
		}

	}

	public BoundingBoxFilter {
		Objects.requireNonNull(aspectRatio);
		Objects.requireNonNull(widthCheck);
		if (imageWidth <= 0 || imageHeight <= 0) {
			throw new IllegalArgumentException("Invalid box calibration resolution");
		}
	}

	Optional<DetectionRejectionReason> check(Optional<BoundingBox> box) {
		if (box.isEmpty()) {
			return Optional.of(MISSING_BOX);
		}
		if (box.get().isClipped(imageWidth, imageHeight)) {
			return Optional.of(CLIPPED_BOX);
		}
		if (aspectRatio.isPresent()) {
			double ratio = box.get().widthPixels() / box.get().heightPixels();
			if (!ToleranceMath.isInRange(ratio, aspectRatio.get().minimum(), aspectRatio.get().maximum())) {
				return Optional.of(ASPECT_RATIO);
			}
		}
		return Optional.empty();
	}

	Optional<DetectionRejectionReason> checkWidth(Pose3d camera, ObjectBearing bearing, Translation3d position) {
		if (widthCheck.isEmpty()) {
			return Optional.empty();
		}
		var width = widthCheck.get();
		double depth = FieldMath.getRelativeTranslation(camera, position).getX();
		double measured = bearing.detection().boundingBox().orElseThrow().widthPixels() * depth / width.focalLengthXPixels();
		double expected = bearing.type().widthMeters().orElseThrow();
		if (depth <= 0 || !ToleranceMath.isNear(expected, measured, width.toleranceMeters())) {
			return Optional.of(INCONSISTENT_WIDTH);
		}
		return Optional.empty();
	}

}
