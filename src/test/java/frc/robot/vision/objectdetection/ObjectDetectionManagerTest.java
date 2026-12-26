package frc.robot.vision.objectdetection;

import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.objectdetection.ObjectDetectionManager.Source;
import frc.robot.vision.objectdetection.ObjectDetectionManager.SourceStatus;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO.InputStatus;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class ObjectDetectionManagerTest {

	private double nowSeconds = 1.0;
	private final FakeObjectDetectionIO front = new FakeObjectDetectionIO("Front", 2);
	private final List<ObjectDetectionFrame> processed = new ArrayList<>();
	private final List<DetectedObjectObservation> results = new ArrayList<>(List.of(new DetectedObjectObservation()));
	private final Source source = new Source(front, 2, 0.1, 3, frame -> {
		processed.add(frame);
		return results;
	});
	private final ObjectDetectionManager manager = new ObjectDetectionManager(List.of(source), () -> nowSeconds);

	private void updateAt(double timeSeconds) {
		nowSeconds = timeSeconds;
		manager.update();
	}

	@Test
	void allowsAnUnconfiguredTemplate() {
		var empty = new ObjectDetectionManager(List.of(), () -> nowSeconds);
		empty.update();
		assertTrue(empty.getRobotRelativeObjectTranslations().isEmpty());
	}

	@Test
	void rejectsAmbiguousSourcesAndInvalidLimits() {
		var other = new FakeObjectDetectionIO("Front", 3);
		var duplicate = new Source(other, 3, 1, 5, frame -> List.of());
		assertThrows(IllegalArgumentException.class, () -> new ObjectDetectionManager(List.of(source, duplicate)));
		assertThrows(IllegalArgumentException.class, () -> new Source(front, 2, Double.NaN, 3, frame -> List.of()));
		assertThrows(IllegalArgumentException.class, () -> new Source(front, 2, 0.1, 0, frame -> List.of()));
	}

	@Test
	void pollsOncePerUpdateAndProcessesEachFrameOnlyOnce() {
		ObjectDetector detector = manager;
		front.publish(41, 1.0, 3, 7);
		for (int cycle = 0; cycle < 5; cycle++) {
			updateAt(1.0 + cycle * 0.02);
		}
		for (int read = 0; read < 10; read++) {
			assertEquals(results, detector.getRobotRelativeObjectTranslations());
			assertEquals(SourceStatus.DUPLICATE, manager.getSourceStatus("Front"));
			assertSame(processed.get(0), manager.getLatestFrame("Front").orElseThrow());
		}
		assertEquals(5, front.polls);
		assertEquals(1, processed.size());
		assertEquals(1.0, processed.get(0).captureTimeSeconds());
		assertEquals(2, processed.get(0).detections().size());

		updateAt(1.1);
		assertTrue(detector.getRobotRelativeObjectTranslations().isEmpty());
		assertEquals(SourceStatus.STALE, manager.getSourceStatus("Front"));
	}

	@Test
	void emptyFrameClearsImmediatelyAndSilenceExpiresFromCapture() {
		front.publish(5, 1.0, 1);
		manager.update();
		front.publish(6, 1.01);
		updateAt(1.02);
		assertEquals(SourceStatus.EMPTY_FRAME, manager.getSourceStatus("Front"));
		assertTrue(manager.getLatestFrame("Front").orElseThrow().detections().isEmpty());
		assertTrue(manager.getRobotRelativeObjectTranslations().isEmpty());

		front.publish(7, 1.03, 2);
		updateAt(1.09);
		front.stopPublishing();
		updateAt(1.12);
		assertEquals(SourceStatus.NO_UPDATE, manager.getSourceStatus("Front"));
		assertEquals(results, manager.getRobotRelativeObjectTranslations());
		updateAt(1.14);
		assertTrue(manager.getLatestFrame("Front").isEmpty());
		assertTrue(manager.getRobotRelativeObjectTranslations().isEmpty());
	}

	@Test
	void snapshotsDoNotAliasMutableInputsOrProcessingResults() {
		int[] classIDs = { 3 };
		front.publish(8, 1.0, classIDs);
		front.publication = front.publication.andThen(inputs -> inputs.classIDs = classIDs);
		manager.update();
		var observations = manager.getRobotRelativeObjectTranslations();
		var detections = manager.getLatestFrame("Front").orElseThrow().detections();
		classIDs[0] = 9;
		results.clear();
		assertThrows(UnsupportedOperationException.class, observations::clear);
		assertThrows(UnsupportedOperationException.class, detections::clear);
		front.publish(9, 1.01, 5);
		updateAt(1.02);
		assertEquals(3, detections.get(0).classID());
		assertEquals(1, observations.size());
		assertTrue(manager.getRobotRelativeObjectTranslations().isEmpty());
	}

	@Test
	void aDelayedFrameCannotAdvanceTheAcceptedFrameID() {
		front.publish(10, 1.0, 2);
		manager.update();
		front.publish(100, 0.7, 2);
		front.publication = front.publication.andThen(inputs -> inputs.publishMicros = 1_010_000);
		updateAt(1.02);
		front.publish(11, 1.03, 3);
		updateAt(1.04);
		assertEquals(11, manager.getLatestFrame("Front").orElseThrow().frameID());
		assertEquals(2, processed.size());
	}

	@Test
	void failedAdapterDoesNotInterruptOtherSourcesAndCanRecover() {
		var rear = new FakeObjectDetectionIO("Rear", 1);
		var rearSource = new Source(rear, 1, 0.1, 4, frame -> List.of(new DetectedObjectObservation()));
		var both = new ObjectDetectionManager(List.of(source, rearSource), () -> nowSeconds);
		front.publish(1, 1.0, 4);
		both.update();
		front.publication = inputs -> {
			throw new IllegalStateException("Camera unavailable");
		};
		rear.publish(2, 1.01, 3);
		nowSeconds = 1.02;
		both.update();
		assertEquals(SourceStatus.IO_ERROR, both.getSourceStatus("Front"));
		assertTrue(both.getLatestFrame("Front").isEmpty());
		assertEquals(SourceStatus.NEW_FRAME, both.getSourceStatus("Rear"));
		assertEquals(1, both.getRobotRelativeObjectTranslations().size());
		front.publish(2, 1.02, 4);
		both.update();
		assertEquals(2, both.getRobotRelativeObjectTranslations().size());
	}

	@Test
	void failingProcessorDoesNotPublishOrRetryTheFailedFrame() {
		var camera = new Source(front, 2, 0.1, 3, frame -> {
			if (frame.frameID() == 2) {
				throw new IllegalArgumentException("Invalid measurement");
			}
			return results;
		});
		var detector = new ObjectDetectionManager(List.of(camera), () -> nowSeconds);
		front.publish(1, 0.98, 2);
		detector.update();
		front.publish(2, 0.99, 3);
		detector.update();
		assertEquals(SourceStatus.PROCESSING_ERROR, detector.getSourceStatus("Front"));
		assertTrue(detector.getRobotRelativeObjectTranslations().isEmpty());
		detector.update();
		assertEquals(SourceStatus.DUPLICATE, detector.getSourceStatus("Front"));
		front.publish(3, 1.0, 2);
		detector.update();
		assertEquals(results, detector.getRobotRelativeObjectTranslations());
	}

	@Test
	void wrongPipelineAndMissingDataClearOnlyTheCurrentSnapshot() {
		front.publish(1, 0.98, 1);
		manager.update();
		front.publish(2, 0.99, 1);
		front.publication = front.publication.andThen(inputs -> inputs.pipelineIndex = 0);
		manager.update();
		assertEquals(SourceStatus.WRONG_PIPELINE, manager.getSourceStatus("Front"));
		assertTrue(manager.getLatestFrame("Front").isEmpty());
		assertTrue(manager.getRobotRelativeObjectTranslations().isEmpty());

		front.publish(3, 1.0, 1);
		front.publication = front.publication.andThen(inputs -> inputs.classIDs = null);
		manager.update();
		assertEquals(SourceStatus.MALFORMED, manager.getSourceStatus("Front"));
		front.publish(4, 1.01, 1);
		updateAt(1.02);
		assertEquals(results, manager.getRobotRelativeObjectTranslations());
	}

	@Test
	void dropsStaleAndOutOfOrderPacketsWithoutReplacingFreshResults() {
		front.publish(10, 0.3, 1);
		manager.update();
		assertEquals(SourceStatus.STALE, manager.getSourceStatus("Front"));
		assertTrue(processed.isEmpty());

		front.publish(12, 1.0, 1);
		manager.update();
		front.publish(11, 1.01);
		updateAt(1.02);
		assertEquals(SourceStatus.OUT_OF_ORDER, manager.getSourceStatus("Front"));
		front.publish(13, 0.98);
		front.publication = front.publication.andThen(inputs -> inputs.publishMicros = 1_020_000);
		updateAt(1.03);
		assertEquals(SourceStatus.OUT_OF_ORDER, manager.getSourceStatus("Front"));
		assertEquals(12, manager.getLatestFrame("Front").orElseThrow().frameID());
		assertEquals(results, manager.getRobotRelativeObjectTranslations());
		assertEquals(1, processed.size());
	}

	@Test
	void incompleteFrameCannotInheritThePreviousDetections() {
		front.publish(1, 1.0, 3);
		manager.update();

		front.publication = inputs -> {
			inputs.status = InputStatus.FRAME;
			inputs.frameID = 2;
			inputs.pipelineIndex = 2;
			inputs.publishMicros = 1_010_000;
			inputs.captureTimeSeconds = 1.01;
			inputs.timestampOrigin = TimestampOrigin.CAPTURE;
			// The adapter did not supply a detection payload, even an explicitly empty one.
		};
		updateAt(1.02);
		assertEquals(SourceStatus.MALFORMED, manager.getSourceStatus("Front"));
		assertTrue(manager.getLatestFrame("Front").isEmpty());
		assertTrue(manager.getRobotRelativeObjectTranslations().isEmpty());
		assertEquals(1, processed.size());

		front.publish(3, 1.03);
		updateAt(1.04);
		assertEquals(SourceStatus.EMPTY_FRAME, manager.getSourceStatus("Front"));
	}

	@Test
	void reconnectRequiresANewerPublicationThanTheDisconnectedCache() {
		front.publish(40, 1.0, 3);
		manager.update();
		front.connected = false;
		front.publish(41, 1.01, 3);
		updateAt(1.02);
		front.connected = true;
		updateAt(1.03);
		assertTrue(manager.getLatestFrame("Front").isEmpty());
		assertEquals(1, processed.size());

		front.publish(42, 1.04, 7);
		updateAt(1.05);
		assertEquals(SourceStatus.NEW_FRAME, manager.getSourceStatus("Front"));
		assertEquals(2, processed.size());
	}

	@Test
	void disconnectAndRestartNeverResurrectCachedPublications() {
		front.publish(42, 1.0, 3);
		manager.update();
		front.connected = false;
		updateAt(1.01);
		assertEquals(SourceStatus.DISCONNECTED, manager.getSourceStatus("Front"));
		front.connected = true;
		updateAt(1.02);
		assertTrue(manager.getRobotRelativeObjectTranslations().isEmpty());

		front.session++;
		updateAt(1.03);
		assertTrue(manager.getLatestFrame("Front").isEmpty());
		front.publish(0, 1.04, 7);
		updateAt(1.05);
		assertEquals(SourceStatus.NEW_FRAME, manager.getSourceStatus("Front"));
		assertEquals(1, manager.getLatestFrame("Front").orElseThrow().session());

		front.session = 0;
		front.publish(44, 1.06);
		updateAt(1.07);
		assertEquals(SourceStatus.OUT_OF_ORDER, manager.getSourceStatus("Front"));
		assertEquals(0, manager.getLatestFrame("Front").orElseThrow().frameID());
		assertEquals(2, processed.size());
	}

	@Test
	void rejectsMalformedPayloadsAndBadTimestamps() {
		front.publish(1, 1.0, 1);
		manager.update();
		front.publish(2, 1.01, 2);
		front.publication = front.publication.andThen(inputs -> inputs.boxPixels = new double[3]);
		updateAt(1.02);
		assertEquals(SourceStatus.MALFORMED, manager.getSourceStatus("Front"));
		assertTrue(manager.getRobotRelativeObjectTranslations().isEmpty());

		front.publish(3, 1.02, 2);
		front.publication = front.publication.andThen(inputs -> inputs.captureTimeSeconds = Double.NaN);
		updateAt(1.03);
		assertEquals(SourceStatus.MALFORMED, manager.getSourceStatus("Front"));
		front.publish(4, 1.04, 2);
		front.publication = front.publication.andThen(inputs -> inputs.timestampOrigin = TimestampOrigin.UNKNOWN);
		updateAt(1.05);
		assertEquals(SourceStatus.MALFORMED, manager.getSourceStatus("Front"));
		front.publish(5, 1.07, 2);
		updateAt(1.06);
		assertEquals(SourceStatus.MALFORMED, manager.getSourceStatus("Front"));
		front.publish(6, 1.08, 1, 2, 3, 4);
		updateAt(1.09);
		assertEquals(SourceStatus.OVERFLOW, manager.getSourceStatus("Front"));
		assertEquals(1, processed.size());
	}

	@Test
	void camerasUseIndependentPipelinesProcessorsAndFreshnessLimits() {
		var rear = new FakeObjectDetectionIO("Rear", 5);
		var rearObservation = new DetectedObjectObservation();
		var rearSource = new Source(rear, 5, 0.5, 10, frame -> List.of(rearObservation));
		var both = new ObjectDetectionManager(List.of(source, rearSource), () -> nowSeconds);
		front.publish(1, 1.0, 3);
		rear.publish(1, 1.0, 9);
		both.update();
		assertEquals(2, both.getRobotRelativeObjectTranslations().size());
		assertSame(results.get(0), both.getRobotRelativeObjectTranslations().get(0));

		nowSeconds = 1.2;
		both.update();
		assertEquals(SourceStatus.STALE, both.getSourceStatus("Front"));
		assertSame(rearObservation, both.getRobotRelativeObjectTranslations().get(0));

		front.publish(2, 1.2, 1);
		front.publication = front.publication.andThen(inputs -> inputs.pipelineIndex = 5);
		both.update();
		assertEquals(SourceStatus.WRONG_PIPELINE, both.getSourceStatus("Front"));
		front.publication = inputs -> inputs.status = InputStatus.MALFORMED;
		both.update();
		assertEquals(SourceStatus.MALFORMED, both.getSourceStatus("Front"));
		assertEquals(1, both.getRobotRelativeObjectTranslations().size());
		assertSame(rearObservation, both.getRobotRelativeObjectTranslations().get(0));
		assertEquals(4, front.polls);
		assertEquals(4, rear.polls);
	}

}
