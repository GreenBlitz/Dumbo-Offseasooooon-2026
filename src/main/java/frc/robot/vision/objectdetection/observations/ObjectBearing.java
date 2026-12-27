package frc.robot.vision.objectdetection.observations;

import frc.robot.vision.DetectedObjectType;

/** Typed camera-relative measurement. A usable bearing does not imply that depth is known. */
public record ObjectBearing(DetectionKey key, DetectedObjectType type, double timestampSeconds, RawObjectDetection detection) {}
