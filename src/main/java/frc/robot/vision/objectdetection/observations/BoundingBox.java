package frc.robot.vision.objectdetection.observations;

/** Pixels in the source image, measured from the top left with positive X right and positive Y down. */
public record BoundingBox(double centerXPixels, double centerYPixels, double widthPixels, double heightPixels) {}
