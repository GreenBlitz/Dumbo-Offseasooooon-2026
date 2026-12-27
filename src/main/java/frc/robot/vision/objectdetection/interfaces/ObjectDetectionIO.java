package frc.robot.vision.objectdetection.interfaces;

import frc.robot.hardware.ConnectedInput;
import frc.robot.vision.objectdetection.observations.BoundingBox;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;
import org.littletonrobotics.junction.AutoLog;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;

public interface ObjectDetectionIO {

	String getName();

	/** Report connection and session on each poll. Increase session on a confirmed restart. */
	void updateInputs(ObjectDetectionInputs inputs);

	/** Adapters with a live clock may defer exposures newer than the deterministic loop timestamp. */
	default void updateInputs(ObjectDetectionInputs inputs, double loopSeconds) {
		updateInputs(inputs);
	}

	enum InputStatus {
		/** Leave the previous measurement to expire on its original timestamp. */
		NO_UPDATE,
		/** Supply one complete publication, including a valid empty scene. */
		FRAME,
		WRONG_PIPELINE,
		MALFORMED,
		OVERFLOW,
		IO_ERROR
	}

	@AutoLog
	class ObjectDetectionInputs extends ConnectedInput {

		public InputStatus status = InputStatus.NO_UPDATE;
		public long session;
		public long frameID = -1;
		public int pipelineIndex = -1;
		// Monotonic publication time on the robot clock, including across camera restarts.
		public long publishMicros = -1;
		public double captureTimeSeconds = Double.NaN;
		public double latencySeconds;
		public TimestampOrigin timestampOrigin = TimestampOrigin.UNKNOWN;

		public int[] classIDs = new int[0];
		public double[] yawRadians = new double[0];
		public double[] pitchRadians = new double[0];
		public double[] areaPercentage = new double[0];
		public boolean[] hasConfidence = new boolean[0];
		public double[] confidence = new double[0];
		public boolean[] hasBox = new boolean[0];
		// Reserve center X, center Y, width and height for every detection, including missing boxes.
		public double[] boxPixels = new double[0];

		/** A FRAME must supply its own metadata and payload. Missing data is distinct from an explicit empty scene. */
		public void beginPoll() {
			connected = false;
			status = InputStatus.NO_UPDATE;
			session = 0;
			frameID = -1;
			pipelineIndex = -1;
			publishMicros = -1;
			captureTimeSeconds = Double.NaN;
			latencySeconds = 0;
			timestampOrigin = TimestampOrigin.UNKNOWN;
			classIDs = null;
			yawRadians = null;
			pitchRadians = null;
			areaPercentage = null;
			hasConfidence = null;
			confidence = null;
			hasBox = null;
			boxPixels = null;
		}

		/** Adapters can supply domain objects without depending on the AdvantageKit array layout. */
		public void setDetections(List<RawObjectDetection> detections) {
			int count = detections.size();
			classIDs = new int[count];
			yawRadians = new double[count];
			pitchRadians = new double[count];
			areaPercentage = new double[count];
			hasConfidence = new boolean[count];
			confidence = new double[count];
			hasBox = new boolean[count];
			boxPixels = new double[4 * count];
			for (int i = 0; i < count; i++) {
				RawObjectDetection detection = detections.get(i);
				classIDs[i] = detection.classID();
				yawRadians[i] = detection.yawRadians();
				pitchRadians[i] = detection.pitchRadians();
				areaPercentage[i] = detection.areaPercentage();
				hasConfidence[i] = detection.confidence().isPresent();
				confidence[i] = detection.confidence().orElse(0);
				hasBox[i] = detection.boundingBox().isPresent();
				if (hasBox[i]) {
					BoundingBox box = detection.boundingBox().get();
					boxPixels[4 * i] = box.centerXPixels();
					boxPixels[4 * i + 1] = box.centerYPixels();
					boxPixels[4 * i + 2] = box.widthPixels();
					boxPixels[4 * i + 3] = box.heightPixels();
				}
			}
		}

		/** Never pass a broken or oversized payload to the logger. Preserve its failure status for replay. */
		public void validateForLogging(int maximumDetections) {
			if (status == null || timestampOrigin == null || (status == InputStatus.FRAME && !hasValidLayout())) {
				status = InputStatus.MALFORMED;
				timestampOrigin = TimestampOrigin.UNKNOWN;
			} else if (status == InputStatus.FRAME && classIDs.length > maximumDetections) {
				status = InputStatus.OVERFLOW;
			}
			if (status != InputStatus.FRAME) {
				setDetections(List.of());
			}
		}

		public boolean hasValidLayout() {
			if (classIDs == null) {
				return false;
			}
			int count = classIDs.length;
			return (yawRadians != null && yawRadians.length == count)
				&& (pitchRadians != null && pitchRadians.length == count)
				&& (areaPercentage != null && areaPercentage.length == count)
				&& (hasConfidence != null && hasConfidence.length == count)
				&& (confidence != null && confidence.length == count)
				&& (hasBox != null && hasBox.length == count)
				&& (boxPixels != null && boxPixels.length == 4L * count);
		}

		public ObjectDetectionFrame toFrame(String source) {
			var detections = new ArrayList<RawObjectDetection>(classIDs.length);
			for (int i = 0; i < classIDs.length; i++) {
				detections.add(
					new RawObjectDetection(
						classIDs[i],
						hasConfidence[i] ? OptionalDouble.of(confidence[i]) : OptionalDouble.empty(),
						yawRadians[i],
						pitchRadians[i],
						areaPercentage[i],
						hasBox[i] ? Optional.of(getBoundingBox(i)) : Optional.empty()
					)
				);
			}
			return new ObjectDetectionFrame(source, session, frameID, pipelineIndex, captureTimeSeconds, timestampOrigin, detections);
		}

		private BoundingBox getBoundingBox(int index) {
			int offset = 4 * index;
			return new BoundingBox(boxPixels[offset], boxPixels[offset + 1], boxPixels[offset + 2], boxPixels[offset + 3]);
		}

	}

}
