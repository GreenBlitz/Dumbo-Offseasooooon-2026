package frc.robot.vision.objectdetection.configuration;

/** Distances are horizontal. Set beta to zero to disable velocity estimation. */
public record ObjectTrackingConfig(
	int confirmationHits,
	double expirationSeconds,
	double associationDistanceMeters,
	double maximumSpeedMetersPerSecond,
	double alpha,
	double beta,
	double maximumPoseStepMeters,
	double maximumHeadingStepRadians,
	Alignment alignment
) {

	/** Hold only tracking measurements until the capture window and the allowed delivery delay have elapsed. */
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
			confirmationHits < 1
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
