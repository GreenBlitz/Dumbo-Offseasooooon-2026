package frc.robot.vision.objectdetection.calculations;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.interfaces.ObjectPositionCalculator;
import frc.robot.vision.objectdetection.observations.BoundingBox;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.DoubleFunction;

/** Independent measured standard deviations. Leave the entire model absent until calibrated. */
public record ObjectDetectionUncertainty(double yawRadians, double pitchRadians, double widthPixels, double mountHeightMeters) {

	public ObjectDetectionUncertainty(double yawRadians, double pitchRadians, double widthPixels) {
		this(yawRadians, pitchRadians, widthPixels, 0);
	}

	public ObjectDetectionUncertainty {
		if (
			yawRadians <= 0
				|| pitchRadians <= 0
				|| widthPixels < 0
				|| mountHeightMeters < 0
				|| !Double.isFinite(yawRadians + pitchRadians + widthPixels + mountHeightMeters)
		) {
			throw new IllegalArgumentException("Invalid object measurement uncertainty");
		}
	}

	public OptionalDouble estimate(ObjectPositionCalculator calculator, Pose3d camera, DetectedObjectType type, RawObjectDetection raw) {
		double yawError = contribution(yawRadians, offset -> calculator.calculate(camera, type, perturb(raw, offset, 0, 0)));
		double pitchError = contribution(pitchRadians, offset -> calculator.calculate(camera, type, perturb(raw, 0, offset, 0)));
		double error = Math.hypot(yawError, pitchError);
		if (widthPixels > 0 && raw.boundingBox().isPresent()) {
			error = Math.hypot(error, contribution(widthPixels, offset -> calculator.calculate(camera, type, perturb(raw, 0, 0, offset))));
		}
		if (mountHeightMeters > 0) {
			error = Math.hypot(error, contribution(mountHeightMeters, offset -> {
				var shifted = new Pose3d(camera.getX(), camera.getY(), camera.getZ() + offset, camera.getRotation());
				return calculator.calculate(shifted, type, raw);
			}));
		}
		return Double.isFinite(error) ? OptionalDouble.of(error) : OptionalDouble.empty();
	}

	private static double contribution(double sigma, DoubleFunction<Optional<Translation3d>> sample) {
		var low = sample.apply(-sigma).map(Translation3d::toTranslation2d);
		var high = sample.apply(sigma).map(Translation3d::toTranslation2d);
		return low.isPresent() && high.isPresent() ? low.get().getDistance(high.get()) / 2 : Double.NaN;
	}

	private static RawObjectDetection perturb(RawObjectDetection raw, double yaw, double pitch, double width) {
		var box = raw.boundingBox();
		if (width != 0) {
			box = box.map(b -> new BoundingBox(b.centerXPixels(), b.centerYPixels(), b.widthPixels() + width, b.heightPixels()));
		}
		return new RawObjectDetection(
			raw.classID(),
			raw.confidence(),
			raw.yawRadians() + yaw,
			raw.pitchRadians() + pitch,
			raw.areaPercentage(),
			box,
			raw.label()
		);
	}

}
