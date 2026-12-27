package frc.robot.vision.objectdetection;

import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.objectdetection.ObjectDetectionProcessor.Result;
import frc.robot.vision.objectdetection.filters.DetectionRejectionReason;
import org.littletonrobotics.junction.Logger;

import java.util.List;

/** AdvantageKit records must have fixed-size fields. Store names separately and use NaN for unmeasured scores and errors. */
public final class ObjectDetectionLog {

	public record Measurement(
		Translation3d robotRelativeObjectTranslation,
		double timestampSeconds,
		double confidence,
		double positionErrorMeters
	) {}

	private ObjectDetectionLog() {}

	static void recordResult(String logPath, Result result, long droppedFrames) {
		recordObservations(logPath + "/Observations", result.observations());
		Logger.recordOutput(logPath + "/Accepted", result.observations().size());
		Logger.recordOutput(logPath + "/Clusters", result.clusters().size());
		Logger.recordOutput(logPath + "/DroppedFrames", droppedFrames);
		for (DetectionRejectionReason reason : DetectionRejectionReason.values()) {
			Logger.recordOutput(logPath + "/Rejected/" + reason, result.rejections().getOrDefault(reason, 0));
		}
	}

	public static void recordObservations(String path, List<DetectedObjectObservation> observations) {
		var names = new String[observations.size()];
		var measurements = new Measurement[observations.size()];
		for (int i = 0; i < measurements.length; i++) {
			var observation = observations.get(i);
			names[i] = observation.type() == null ? "" : observation.type().name();
			measurements[i] = new Measurement(
				observation.robotRelativeObjectTranslation(),
				observation.timestampSeconds(),
				observation.confidence().orElse(Double.NaN),
				observation.positionErrorMeters().orElse(Double.NaN)
			);
		}
		Logger.recordOutput(path, measurements);
		Logger.recordOutput(path + "Types", names);
	}

}
