package frc.robot.vision.objectdetection.observations;

/** Pixels in the source image, measured from the top left with positive X right and positive Y down. */
public record BoundingBox(double centerXPixels, double centerYPixels, double widthPixels, double heightPixels) {

	public boolean isValid() {
		return Double.isFinite(centerXPixels)
			&& Double.isFinite(centerYPixels)
			&& Double.isFinite(widthPixels)
			&& Double.isFinite(heightPixels)
			&& widthPixels > 0
			&& heightPixels > 0
			&& centerXPixels >= widthPixels / 2
			&& centerYPixels >= heightPixels / 2;
	}

	public boolean isClipped(int imageWidth, int imageHeight) {
		return centerXPixels <= widthPixels / 2
			|| centerYPixels <= heightPixels / 2
			|| centerXPixels + widthPixels / 2 >= imageWidth
			|| centerYPixels + heightPixels / 2 >= imageHeight;
	}

}
