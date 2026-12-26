package frc.robot.vision.objectdetection;

import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;

import java.util.Arrays;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.function.Consumer;

class FakeObjectDetectionIO implements ObjectDetectionIO {

	private final String name;
	private final int pipelineIndex;
	boolean connected = true;
	long session;
	int polls;
	Consumer<ObjectDetectionInputs> publication = inputs -> {};

	FakeObjectDetectionIO(String name, int pipelineIndex) {
		this.name = name;
		this.pipelineIndex = pipelineIndex;
	}

	@Override
	public String getName() {
		return name;
	}

	@Override
	public void updateInputs(ObjectDetectionInputs inputs) {
		polls++;
		inputs.connected = connected;
		inputs.session = session;
		publication.accept(inputs);
	}

	void publish(long frameID, double captureTimeSeconds, int... classIDs) {
		publication = inputs -> {
			inputs.status = InputStatus.FRAME;
			inputs.frameID = frameID;
			inputs.pipelineIndex = pipelineIndex;
			inputs.publishMicros = Math.round(captureTimeSeconds * 1_000_000);
			inputs.captureTimeSeconds = captureTimeSeconds;
			inputs.timestampOrigin = TimestampOrigin.CAPTURE;
			inputs.setDetections(
				Arrays.stream(classIDs)
					.mapToObj(id -> new RawObjectDetection(id, OptionalDouble.empty(), 0, 0, 0, Optional.empty()))
					.toList()
			);
		};
	}

	void stopPublishing() {
		publication = inputs -> {};
	}

}
