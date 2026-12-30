package frc.robot.vision.objectdetection;

import frc.robot.hardware.ConnectedInput;
import frc.robot.vision.objectdetection.ObjectDetectionConfig.Limits;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.TimestampOrigin;
import frc.utils.math.ToleranceMath;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.LogTable;

import java.util.Arrays;
import java.util.List;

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

	/** Set once on registration so a stateful adapter can ignore rejected frames before advancing its own counters. */
	default void setLimits(Limits limits) {}

	/** Each poll starts with fresh inputs. Report connection and session even when there is no new frame. */
	default void updateInputs(ObjectDetectionInputs inputs, double loopSeconds) {}

	enum InputStatus {
		/** Leave the previous measurement to expire on its original timestamp. */
		NO_UPDATE,
		/** The source is alive but the detection stream is unavailable. */
		NO_DATA,
		/** Supply one complete publication, including a valid empty scene. */
		FRAME,
		OUT_OF_ORDER,
		WRONG_PIPELINE,
		MALFORMED,
		OVERFLOW,
		IO_ERROR
	}

	int[] NO_INDICES = new int[0];

	@AutoLog
	class ObjectDetectionMetadata extends ConnectedInput {

		public InputStatus status = InputStatus.NO_UPDATE;
		public long session;
		public long frameID = -1;
		// Sequential camera counters allow estimating drops. Timestamp IDs do not.
		public boolean hasFrameCounter = true;
		public int pipelineIndex = -1;
		// Monotonic publication time on the robot clock, including across camera restarts.
		public long publishMicros = -1;
		public double captureTimeSeconds = Double.NaN;
		public double latencySeconds;
		public TimestampOrigin timestampOrigin = TimestampOrigin.UNKNOWN;
		public int[] malformedIndices = NO_INDICES;

	}

	/** Keep the camera's immutable measurements intact. Only the logger needs a fixed-size representation. */
	class ObjectDetectionInputs extends ObjectDetectionMetadataAutoLogged {

		private List<RawObjectDetection> detections;

		public void setDetections(List<RawObjectDetection> detections) {
			setDetections(detections, List.of());
		}

		public void setDetections(List<RawObjectDetection> detections, List<Integer> malformed) {
			this.detections = List.copyOf(detections);
			malformedIndices = malformed.isEmpty() ? NO_INDICES : malformed.stream().mapToInt(Integer::intValue).toArray();
		}

		public void validateForLogging(int maximumDetections) {
			if (status == null || timestampOrigin == null || status == InputStatus.FRAME && !hasValidLayout()) {
				status = InputStatus.MALFORMED;
				timestampOrigin = TimestampOrigin.UNKNOWN;
			} else if (status == InputStatus.FRAME && detections.size() > maximumDetections - malformedIndices.length) {
				status = InputStatus.OVERFLOW;
			}
			if (status != InputStatus.FRAME) {
				setDetections(List.of());
			}
		}

		private boolean hasValidLayout() {
			if (detections == null || malformedIndices == null || detections.isEmpty() && malformedIndices.length != 0) {
				return false;
			}
			for (var detection : detections) {
				if (detection.confidence() == null || detection.boundingBox() == null || detection.label() == null) {
					return false;
				}
				if (detection.label().filter(String::isBlank).isPresent()) {
					return false;
				}
			}
			int previous = -1;
			for (int index : malformedIndices) {
				if (index <= previous || index >= (long) detections.size() + malformedIndices.length) {
					return false;
				}
				previous = index;
			}
			return true;
		}

		public boolean hasValidTime(double nowSeconds) {
			return timestampOrigin != null
				&& timestampOrigin != TimestampOrigin.UNKNOWN
				&& Double.isFinite(captureTimeSeconds)
				&& ToleranceMath.isInRange(captureTimeSeconds, 0, nowSeconds)
				&& Double.isFinite(latencySeconds)
				&& latencySeconds >= 0;
		}

		public ObjectDetectionFrame toFrame(String source) {
			List<Integer> skipped = malformedIndices.length == 0 ? List.of() : Arrays.stream(malformedIndices).boxed().toList();
			return new ObjectDetectionFrame(source, session, frameID, pipelineIndex, captureTimeSeconds, timestampOrigin, detections, skipped);
		}

		@Override
		public void toLog(LogTable table) {
			super.toLog(table);
			ObjectDetectionLog.writeDetections(table, detections);
		}

		@Override
		public void fromLog(LogTable table) {
			try {
				super.fromLog(table);
				detections = status == InputStatus.FRAME ? ObjectDetectionLog.readDetections(table) : List.of();
			} catch (RuntimeException exception) {
				// A corrupt log entry must not interrupt replay of the other cameras.
				status = InputStatus.MALFORMED;
				setDetections(List.of());
			}
		}

	}

}
