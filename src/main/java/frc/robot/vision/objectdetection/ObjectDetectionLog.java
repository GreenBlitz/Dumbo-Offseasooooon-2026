package frc.robot.vision.objectdetection;

import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.Result;
import frc.robot.vision.objectdetection.RawObjectDetection.BoundingBox;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;

/** AdvantageKit records must have fixed-size fields. Store names separately and use NaN for unmeasured scores and errors. */
public final class ObjectDetectionLog {

	public record Measurement(
		Translation3d robotRelativeObjectTranslation,
		double timestampSeconds,
		double confidence,
		double positionErrorMeters
	) {}

	private ObjectDetectionLog() {}

	/** Fixed-size row in radians, percent and pixels. Preserve the distinction between missing and zero. */
	public record DetectionRow(int id, double yaw, double pitch, double area, boolean scored, double score, boolean boxed, BoundingBox box) {

		private static final BoundingBox NO_BOX = new BoundingBox(0, 0, 0, 0);

		RawObjectDetection toDetection(String label) {
			var confidence = scored ? OptionalDouble.of(score) : OptionalDouble.empty();
			Optional<BoundingBox> bounds = boxed ? Optional.of(box) : Optional.empty();
			return new RawObjectDetection(id, confidence, yaw, pitch, area, bounds, Optional.of(label).filter(s -> !s.isEmpty()));
		}

	}

	static void writeDetections(LogTable table, List<RawObjectDetection> detections) {
		var rows = new DetectionRow[detections.size()];
		var labels = new String[rows.length];
		for (int i = 0; i < rows.length; i++) {
			var raw = detections.get(i);
			var score = raw.confidence();
			var box = raw.boundingBox();
			rows[i] = new DetectionRow(
				raw.classID(),
				raw.yawRadians(),
				raw.pitchRadians(),
				raw.areaPercentage(),
				score.isPresent(),
				score.orElse(0),
				box.isPresent(),
				box.orElse(DetectionRow.NO_BOX)
			);
			labels[i] = raw.label().orElse("");
		}
		table.put("Detections", rows);
		table.put("ClassLabels", labels);
	}

	static List<RawObjectDetection> readDetections(LogTable table) {
		var column = table.get("Detections");
		if (column != null && !"struct:DetectionRow[]".equals(column.customTypeStr)) {
			throw new IllegalArgumentException("Unexpected detection format");
		}
		var rows = column == null ? readLegacyDetections(table) : table.get("Detections", new DetectionRow[0]);
		var labels = table.get("ClassLabels", new String[0]);
		if (labels.length != rows.length && (column != null || labels.length != 0)) {
			throw new IllegalArgumentException("Mismatched detection labels");
		}
		var detections = new ArrayList<RawObjectDetection>(rows.length);
		for (int i = 0; i < rows.length; i++) {
			detections.add(rows[i].toDetection(labels.length == 0 ? "" : labels[i]));
		}
		return detections;
	}

	/** Earlier logs stored columns with four pixel coordinates per target, even without a box. */
	private static DetectionRow[] readLegacyDetections(LogTable table) {
		var ids = table.get("ClassIDs", new int[0]);
		var yaw = table.get("YawRadians").getDoubleArray();
		var pitch = table.get("PitchRadians").getDoubleArray();
		var area = table.get("AreaPercentage").getDoubleArray();
		var scored = table.get("HasConfidence").getBooleanArray();
		var scores = table.get("Confidence").getDoubleArray();
		var boxed = table.get("HasBox").getBooleanArray();
		var pixels = table.get("BoxPixels").getDoubleArray();
		int count = ids.length;
		if (yaw.length != count || pitch.length != count || area.length != count || scores.length != count) {
			throw new IllegalArgumentException("Mismatched detection measurements");
		}
		if (scored.length != count || boxed.length != count || pixels.length != 4L * count) {
			throw new IllegalArgumentException("Mismatched detection flags or boxes");
		}
		var rows = new DetectionRow[count];
		for (int i = 0; i < count; i++) {
			int offset = 4 * i;
			var box = new BoundingBox(pixels[offset], pixels[offset + 1], pixels[offset + 2], pixels[offset + 3]);
			rows[i] = new DetectionRow(ids[i], yaw[i], pitch[i], area[i], scored[i], scores[i], boxed[i], box);
		}
		return rows;
	}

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
