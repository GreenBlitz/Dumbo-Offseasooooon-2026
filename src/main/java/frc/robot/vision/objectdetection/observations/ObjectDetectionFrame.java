package frc.robot.vision.objectdetection.observations;

import java.util.List;

/** One exposure, identified by source, session and frameID. Capture time uses the robot clock. */
public record ObjectDetectionFrame(
	String source,
	long session,
	long frameID,
	int pipelineIndex,
	double captureTimeSeconds,
	TimestampOrigin timestampOrigin,
	List<RawObjectDetection> detections,
	List<Integer> malformedIndices
) {

	public enum TimestampOrigin {
		UNKNOWN,
		CAPTURE,
		PUBLICATION_MINUS_LATENCY
	}

	public ObjectDetectionFrame(
		String source,
		long session,
		long frameID,
		int pipelineIndex,
		double captureTimeSeconds,
		TimestampOrigin timestampOrigin,
		List<RawObjectDetection> detections
	) {
		this(source, session, frameID, pipelineIndex, captureTimeSeconds, timestampOrigin, detections, List.of());
	}

	public ObjectDetectionFrame {
		detections = List.copyOf(detections);
		malformedIndices = List.copyOf(malformedIndices);
	}

}
