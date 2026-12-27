package frc.robot.vision.objectdetection.interfaces;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.Optional;

@FunctionalInterface
public interface ObjectPositionCalculator {

	Optional<Translation3d> calculate(Pose3d robotRelativeCamera, DetectedObjectType type, RawObjectDetection detection);

}
