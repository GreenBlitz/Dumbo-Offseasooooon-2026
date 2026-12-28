package frc.robot.vision.objectdetection;

import java.util.Optional;
import java.util.OptionalDouble;

/** Principal-point angles are positive left and up. Area is a percentage of the whole image. */
public record RawObjectDetection(
	int classID,
	OptionalDouble confidence,
	double yawRadians,
	double pitchRadians,
	double areaPercentage,
	Optional<BoundingBox> boundingBox,
	Optional<String> label
) {

	public boolean hasValidAngles() {
		return Math.abs(yawRadians) < Math.PI / 2 && Math.abs(pitchRadians) < Math.PI / 2;
	}

	RawObjectDetection withOffsets(double yaw, double pitch, double width) {
		var box = boundingBox;
		if (width != 0) {
			box = box.map(b -> new BoundingBox(b.centerXPixels(), b.centerYPixels(), b.widthPixels() + width, b.heightPixels()));
		}
		return new RawObjectDetection(classID, confidence, yawRadians + yaw, pitchRadians + pitch, areaPercentage, box, label);
	}

	/** Pixels in the source image, measured from the top left with positive X right and positive Y down. */
	public record BoundingBox(double centerXPixels, double centerYPixels, double widthPixels, double heightPixels) {

		public static BoundingBox fromEdges(double left, double top, double right, double bottom) {
			return new BoundingBox((left + right) / 2, (top + bottom) / 2, right - left, bottom - top);
		}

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

}
