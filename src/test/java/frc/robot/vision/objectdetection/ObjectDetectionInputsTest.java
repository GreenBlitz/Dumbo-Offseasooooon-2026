package frc.robot.vision.objectdetection;

import frc.robot.vision.objectdetection.interfaces.ObjectDetectionInputsAutoLogged;
import frc.robot.vision.objectdetection.observations.BoundingBox;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ObjectDetectionInputsTest {

	@Test
	void advantageKitRoundTripPreservesFrameMetadataAndOptionalValues() {
		var camera = new FakeObjectDetectionIO("Camera", 4);
		camera.session = 3;
		camera.publish(15, 1.0, 2, 8);
		var original = new ObjectDetectionInputsAutoLogged();
		camera.updateInputs(original);
		original.timestampOrigin = TimestampOrigin.PUBLICATION_MINUS_LATENCY;
		original.latencySeconds = 0.02;
		original.publishMicros = 1_020_000;
		var detections = List.of(
			new RawObjectDetection(2, OptionalDouble.of(0), -0.2, 0, 1.0, Optional.empty()),
			new RawObjectDetection(8, OptionalDouble.empty(), 0, 0.1, 5.0, Optional.of(new BoundingBox(200, 100, 30, 40)))
		);
		original.setDetections(detections);

		var log = new LogTable(1_020_000);
		original.toLog(log);
		var replayed = new ObjectDetectionInputsAutoLogged();
		replayed.fromLog(log);
		assertTrue(replayed.connected);
		assertTrue(replayed.hasValidLayout());
		assertEquals(original.status, replayed.status);
		assertEquals(original.publishMicros, replayed.publishMicros);
		assertEquals(original.latencySeconds, replayed.latencySeconds);

		var frame = replayed.toFrame(camera.getName());
		assertEquals(original.toFrame(camera.getName()), frame);
		assertEquals(detections, frame.detections());
	}

}
