package frc.robot.vision.objectdetection.interfaces;

import frc.robot.hardware.ConnectedInput;
import frc.robot.vision.objectdetection.observations.BoundingBox;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;
import frc.utils.math.ToleranceMath;
import org.littletonrobotics.junction.AutoLog;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;

/** A replay source supplies only its name. Live adapters also fill the per-loop inputs. */
@FunctionalInterface
public interface ObjectDetectionIO {

	String getName();

	/** Names identify both the camera and its AdvantageKit log path. */
	static String validateName(String name) {
		if (name == null || name.isBlank() || name.contains("/")) {
			throw new IllegalArgumentException("Invalid object detection source name " + name);
		}
		return name;
	}

	/** Report connection and session on each poll. Increase session on a confirmed restart. */
	default void updateInputs(ObjectDetectionInputs inputs) {}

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

		// Avoid allocating one array per field on every silent poll.
		private static class Empty {

			private static final int[] INTS = new int[0];
			private static final String[] LABELS = new String[0];
			private static final boolean[] FLAGS = new boolean[0];
			private static final double[] VALUES = new double[0];

		}

		public InputStatus status = InputStatus.NO_UPDATE;
		public long session;
		public long frameID = -1;
		public int pipelineIndex = -1;
		// Monotonic publication time on the robot clock, including across camera restarts.
		public long publishMicros = -1;
		public double captureTimeSeconds = Double.NaN;
		public double latencySeconds;
		public TimestampOrigin timestampOrigin = TimestampOrigin.UNKNOWN;

		public int[] classIDs = Empty.INTS;
		// Empty arrays also support replaying earlier logs without labels or skipped entries.
		public String[] classLabels = Empty.LABELS;
		public int[] malformedIndices = Empty.INTS;
		public double[] yawRadians = Empty.VALUES;
		public double[] pitchRadians = Empty.VALUES;
		public double[] areaPercentage = Empty.VALUES;
		public boolean[] hasConfidence = Empty.FLAGS;
		public double[] confidence = Empty.VALUES;
		public boolean[] hasBox = Empty.FLAGS;
		// Reserve center X, center Y, width and height for every detection, including missing boxes.
		public double[] boxPixels = Empty.VALUES;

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
			classLabels = Empty.LABELS;
			malformedIndices = Empty.INTS;
			yawRadians = pitchRadians = areaPercentage = confidence = boxPixels = null;
			hasConfidence = hasBox = null;
		}

		/** Adapters can supply domain objects without depending on the AdvantageKit array layout. */
		public void setDetections(List<RawObjectDetection> detections) {
			setDetections(detections, List.of());
		}

		public void setDetections(List<RawObjectDetection> detections, List<Integer> malformed) {
			int count = detections.size();
			malformedIndices = malformed.isEmpty() ? Empty.INTS : malformed.stream().mapToInt(Integer::intValue).toArray();
			if (count == 0) {
				classLabels = Empty.LABELS;
				classIDs = Empty.INTS;
				yawRadians = pitchRadians = areaPercentage = confidence = boxPixels = Empty.VALUES;
				hasConfidence = hasBox = Empty.FLAGS;
				return;
			}
			classLabels = new String[count];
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
				classLabels[i] = detection.label().orElse("");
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
			} else if (status == InputStatus.FRAME && exceedsLimit(maximumDetections)) {
				status = InputStatus.OVERFLOW;
			}
			if (status != InputStatus.FRAME) {
				setDetections(List.of());
			}
		}

		public boolean exceedsLimit(int maximumDetections) {
			return classIDs != null && malformedIndices != null && classIDs.length > maximumDetections - malformedIndices.length;
		}

		public boolean hasValidTime(double nowSeconds) {
			return timestampOrigin != null
				&& timestampOrigin != TimestampOrigin.UNKNOWN
				&& Double.isFinite(captureTimeSeconds)
				&& ToleranceMath.isInRange(captureTimeSeconds, 0, nowSeconds)
				&& Double.isFinite(latencySeconds)
				&& latencySeconds >= 0;
		}

		public boolean hasValidLayout() {
			if (classIDs == null || classLabels == null || malformedIndices == null) {
				return false;
			}
			int count = classIDs.length;
			if (classLabels.length != 0 && classLabels.length != count || count == 0 && malformedIndices.length > 0) {
				return false;
			}
			for (String label : classLabels) {
				if (label == null || !label.isEmpty() && label.isBlank()) {
					return false;
				}
			}
			int previous = -1;
			for (int index : malformedIndices) {
				if (index <= previous || index >= (long) count + malformedIndices.length) {
					return false;
				}
				previous = index;
			}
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
				var score = hasConfidence[i] ? OptionalDouble.of(confidence[i]) : OptionalDouble.empty();
				Optional<BoundingBox> box = hasBox[i] ? Optional.of(getBoundingBox(i)) : Optional.empty();
				String name = classLabels.length == 0 ? "" : classLabels[i];
				var label = Optional.ofNullable(name).filter(value -> !value.isEmpty());
				detections.add(new RawObjectDetection(classIDs[i], score, yawRadians[i], pitchRadians[i], areaPercentage[i], box, label));
			}
			List<Integer> skipped = malformedIndices.length == 0 ? List.of() : Arrays.stream(malformedIndices).boxed().toList();
			return new ObjectDetectionFrame(source, session, frameID, pipelineIndex, captureTimeSeconds, timestampOrigin, detections, skipped);
		}

		private BoundingBox getBoundingBox(int index) {
			int offset = 4 * index;
			return new BoundingBox(boxPixels[offset], boxPixels[offset + 1], boxPixels[offset + 2], boxPixels[offset + 3]);
		}

	}

}
