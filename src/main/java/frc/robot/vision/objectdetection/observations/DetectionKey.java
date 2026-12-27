package frc.robot.vision.objectdetection.observations;

/** Index in the original camera frame, before any individual rejection. */
public record DetectionKey(String source, long session, long frameID, int detectionIndex) {}
