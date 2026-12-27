package frc.robot.vision.objectdetection.calculations;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.interfaces.ObjectPositionCalculator;
import frc.robot.vision.objectdetection.observations.BoundingBox;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.OptionalDouble;
import java.util.function.DoubleFunction;

/** Independent measured standard deviations. Leave the entire model absent until calibrated. */
public record ObjectDetectionUncertainty(double yawRadians, double pitchRadians, double widthPixels) {

	public ObjectDetectionUncertainty {
		if (yawRadians <= 0 || pitchRadians <= 0 || widthPixels < 0 || !Double.isFinite(yawRadians + pitchRadians + widthPixels)) {
			throw new IllegalArgumentException("Invalid object measurement uncertainty");
		}
	}

	public OptionalDouble estimate(ObjectPositionCalculator calculator, Pose3d camera, DetectedObjectType type, RawObjectDetection raw) {
		double yawError = contribution(calculator, camera, type, offset -> perturb(raw, offset, 0, 0), yawRadians);
		double pitchError = contribution(calculator, camera, type, offset -> perturb(raw, 0, offset, 0), pitchRadians);
		double error = Math.hypot(yawError, pitchError);
		if (widthPixels > 0 && raw.boundingBox().isPresent()) {
			error = Math.hypot(error, contribution(calculator, camera, type, offset -> perturb(raw, 0, 0, offset), widthPixels));
		}
		return Double.isFinite(error) ? OptionalDouble.of(error) : OptionalDouble.empty();
	}

	private static double contribution(
		ObjectPositionCalculator calculator,
		Pose3d camera,
		DetectedObjectType type,
		DoubleFunction<RawObjectDetection> sample,
		double sigma
	) {
		var low = calculator.calculate(camera, type, sample.apply(-sigma)).map(Translation3d::toTranslation2d);
		var high = calculator.calculate(camera, type, sample.apply(sigma)).map(Translation3d::toTranslation2d);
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
			box
		);
	}

}
