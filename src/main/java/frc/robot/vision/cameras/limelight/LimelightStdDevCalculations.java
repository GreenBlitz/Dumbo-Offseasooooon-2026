package frc.robot.vision.cameras.limelight;

import frc.utils.limelight.LimelightHelpers;
import frc.utils.math.StandardDeviations2D;

import java.util.function.Supplier;

public class LimelightStdDevCalculations {

	public static final StandardDeviations2D DEFAULT_STD_DEVS = new StandardDeviations2D(0.0003, 0.0003, 0.003);

	public static Supplier<StandardDeviations2D> getMT1StdDevsCalculation(
		Limelight limelight,
		StandardDeviations2D tagDistanceFactors,
		StandardDeviations2D stdDevFactors,
		StandardDeviations2D visibleTagsExponents,
		StandardDeviations2D stdDevAdditions
	) {
		return () -> byExponentialTagDistanceDividedByPoweredVisibleTags(
			limelight.getMT1RawData().tagCount(),
			distanceMeters(limelight.getMT1RawData()),
			tagDistanceFactors,
			stdDevFactors,
			visibleTagsExponents,
			stdDevAdditions
		);
	}

	public static Supplier<StandardDeviations2D> getMT2StdDevsCalculation(
		Limelight limelight,
		StandardDeviations2D minStdDevs,
		StandardDeviations2D stdDevFactors
	) {
		return () -> byPrimaryTagDistanceSquared(distanceMeters(limelight.getMT2RawData()), minStdDevs, stdDevFactors);
	}

	private static double distanceMeters(LimelightHelpers.PoseEstimate estimate) {
		if (Double.isFinite(estimate.avgTagDist()) && estimate.avgTagDist() > 0) {
			return estimate.avgTagDist();
		}
		if (estimate.rawFiducials().length > 0) {
			return estimate.rawFiducials()[0].distToCamera();
		}
		return 0;
	}

	private static StandardDeviations2D byPrimaryTagDistanceSquared(
		double primaryTagDistanceFromCamera,
		StandardDeviations2D minStdDevs,
		StandardDeviations2D stdDevFactors
	) {
		double primaryTagDistanceSquared = Math.pow(primaryTagDistanceFromCamera, 2);
		return new StandardDeviations2D(
			Math.max(minStdDevs.xStandardDeviations(), stdDevFactors.xStandardDeviations() * primaryTagDistanceSquared),
			Math.max(minStdDevs.yStandardDeviations(), stdDevFactors.yStandardDeviations() * primaryTagDistanceSquared),
			Math.max(minStdDevs.angleStandardDeviations(), stdDevFactors.angleStandardDeviations() * primaryTagDistanceSquared)
		);
	}

	private static StandardDeviations2D byExponentialTagDistanceDividedByPoweredVisibleTags(
		double numberOfVisibleTags,
		double primaryTagDistanceFromCamera,
		StandardDeviations2D tagDistanceFactors,
		StandardDeviations2D stdDevFactors,
		StandardDeviations2D visibleTagsExponents,
		StandardDeviations2D stdDevAdditions
	) {
		if (numberOfVisibleTags <= 0) {
			return DEFAULT_STD_DEVS;
		}
		return new StandardDeviations2D(
			Math.exp(tagDistanceFactors.xStandardDeviations() * primaryTagDistanceFromCamera)
				* stdDevFactors.xStandardDeviations()
				/ Math.pow(numberOfVisibleTags, visibleTagsExponents.xStandardDeviations())
				+ stdDevAdditions.xStandardDeviations(),
			Math.exp(tagDistanceFactors.yStandardDeviations() * primaryTagDistanceFromCamera)
				* stdDevFactors.yStandardDeviations()
				/ Math.pow(numberOfVisibleTags, visibleTagsExponents.yStandardDeviations())
				+ stdDevAdditions.yStandardDeviations(),
			Math.exp(tagDistanceFactors.angleStandardDeviations() * primaryTagDistanceFromCamera)
				* stdDevFactors.angleStandardDeviations()
				/ Math.pow(numberOfVisibleTags, visibleTagsExponents.angleStandardDeviations())
				+ stdDevAdditions.angleStandardDeviations()
		);
	}

}
