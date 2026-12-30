package frc.robot.vision.objectdetection.tracking;

import frc.utils.time.TimeUtil;

/**
 * Distances are horizontal. Use beta = 0 for stationary pieces. A delayed pose correction can move a track's anchor but cannot undo velocity
 * already inferred from a translation error between captures.
 */
public record ObjectTrackingConfig(
	int confirmationHits,
	double expirationSeconds,
	double associationDistanceMeters,
	double maximumSpeedMetersPerSecond,
	double alpha,
	double beta,
	double maximumPoseStepMeters,
	double maximumHeadingStepRadians,
	Alignment alignment,
	double maximumPoseGapSeconds
) {

	public static final double DEFAULT_MAXIMUM_POSE_GAP_SECONDS = 3 * TimeUtil.DEFAULT_CYCLE_TIME_SECONDS;

	/**
	 * Group captures within windowSeconds. Budget delaySeconds for the slowest camera's full capture-to-robot-loop latency, including inference
	 * and transport. Use zero for both times with one camera.
	 */
	public record Alignment(double windowSeconds, double delaySeconds, double distanceMeters, int capacity) {

		public Alignment {
			if (
				!Double.isFinite(windowSeconds + delaySeconds + distanceMeters)
					|| windowSeconds < 0
					|| delaySeconds < 0
					|| distanceMeters < 0
					|| capacity <= 0
			) {
				throw new IllegalArgumentException("Invalid tracking alignment limits");
			}
		}

	}

	public ObjectTrackingConfig {
		if (
			alignment == null
				|| !Double.isFinite(maximumPoseGapSeconds)
				|| maximumPoseGapSeconds <= 0
				|| confirmationHits < 1
				|| !Double.isFinite(expirationSeconds + associationDistanceMeters + maximumSpeedMetersPerSecond)
				|| expirationSeconds <= alignment.windowSeconds() + alignment.delaySeconds()
				|| associationDistanceMeters <= 0
				|| maximumSpeedMetersPerSecond < 0
				|| !(alpha > 0 && alpha <= 1 && beta >= 0 && beta <= 1)
				|| !Double.isFinite(maximumPoseStepMeters + maximumHeadingStepRadians)
				|| maximumPoseStepMeters <= 0
				|| maximumHeadingStepRadians <= 0
		) {
			throw new IllegalArgumentException("Invalid object tracking configuration");
		}
	}

}
