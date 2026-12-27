package frc.robot.vision.objectdetection.simulation;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO;
import frc.robot.vision.objectdetection.observations.BoundingBox;
import frc.robot.vision.objectdetection.observations.ObjectDetectionFrame.TimestampOrigin;
import frc.robot.vision.objectdetection.observations.RawObjectDetection;
import frc.utils.math.FieldMath;
import frc.utils.math.ToleranceMath;
import frc.utils.time.TimeUtil;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.OptionalDouble;
import java.util.Random;
import java.util.function.DoubleFunction;

/** The scene provides robot-relative targets at exposure time. Generate image measurements for the normal processing path. */
public class SimObjectDetectionIO implements ObjectDetectionIO {

	public record Target(int classID, Translation3d center, double widthMeters, double heightMeters, double confidence, boolean occluded) {}

	public record Settings(
		int widthPixels,
		int heightPixels,
		double focalLengthPixels,
		double framePeriodSeconds,
		double latencySeconds,
		double angleNoiseRadians,
		double frameDropProbability,
		double missProbability,
		double falsePositiveProbability,
		long seed
	) {

		public Settings {
			if (
				widthPixels <= 0
					|| heightPixels <= 0
					|| !Double.isFinite(focalLengthPixels)
					|| focalLengthPixels <= 0
					|| !Double.isFinite(framePeriodSeconds)
					|| framePeriodSeconds <= 0
					|| !Double.isFinite(latencySeconds)
					|| latencySeconds < 0
					|| !Double.isFinite(angleNoiseRadians)
					|| angleNoiseRadians < 0
					|| !ToleranceMath.isInRange(frameDropProbability, 0, 1)
					|| !ToleranceMath.isInRange(missProbability, 0, 1)
					|| !ToleranceMath.isInRange(falsePositiveProbability, 0, 1)
			) {
				throw new IllegalArgumentException("Invalid simulation optics, timing or noise");
			}
		}

	}

	private final String name;
	private final ObjectDetectionConfig config;
	private final Settings settings;
	private final DoubleFunction<List<Target>> sceneAt;
	private final Random random;
	private final int falsePositiveClass;
	private boolean connected = true;
	private long lastFrame = -1;

	public SimObjectDetectionIO(String name, ObjectDetectionConfig config, Settings settings, DoubleFunction<List<Target>> sceneAt) {
		config.validateResolution(settings.widthPixels(), settings.heightPixels());
		this.name = name;
		this.config = config;
		this.settings = settings;
		this.sceneAt = sceneAt;
		random = new Random(settings.seed());
		falsePositiveClass = config.model().classMapping().keySet().stream().min(Integer::compare).orElseThrow();
	}

	public void setConnected(boolean connected) {
		this.connected = connected;
	}

	@Override
	public String getName() {
		return name;
	}

	@Override
	public void updateInputs(ObjectDetectionInputs inputs) {
		updateInputs(inputs, TimeUtil.getCurrentTimeSeconds());
	}

	@Override
	public void updateInputs(ObjectDetectionInputs inputs, double loopSeconds) {
		inputs.beginPoll();
		inputs.connected = connected;
		long frame = (long) Math.floor((loopSeconds - settings.latencySeconds()) / settings.framePeriodSeconds());
		if (frame <= lastFrame) {
			return;
		}
		lastFrame = frame;
		if (!connected || random.nextDouble() < settings.frameDropProbability()) {
			return;
		}

		double capture = frame * settings.framePeriodSeconds();
		var camera = config.mountAt().apply(capture);
		if (camera.isEmpty()) {
			return;
		}
		var detections = new ArrayList<RawObjectDetection>();
		for (Target target : sceneAt.apply(capture)) {
			if (!target.occluded() && random.nextDouble() >= settings.missProbability()) {
				observe(camera.get(), target).ifPresent(detections::add);
			}
		}
		if (random.nextDouble() < settings.falsePositiveProbability()) {
			double score = random.nextDouble();
			double x = random.nextDouble() * settings.widthPixels();
			double y = random.nextDouble() * settings.heightPixels();
			detections.add(measurement(falsePositiveClass, score, x, y, 10, 10));
		}
		inputs.frameID = frame;
		inputs.captureTimeSeconds = capture;
		inputs.latencySeconds = settings.latencySeconds();
		inputs.publishMicros = Math.round((capture + inputs.latencySeconds) * 1e6);
		inputs.timestampOrigin = TimestampOrigin.CAPTURE;
		inputs.pipelineIndex = config.limits().expectedPipelineIndex();
		inputs.status = InputStatus.FRAME;
		inputs.setDetections(detections);
	}

	private Optional<RawObjectDetection> observe(Pose3d camera, Target target) {
		var ray = FieldMath.getRelativeTranslation(camera, target.center());
		if (ray.getX() <= 0) {
			return Optional.empty();
		}
		double scale = settings.focalLengthPixels() / ray.getX();
		double x = settings.widthPixels() / 2.0 - ray.getY() * scale;
		double y = settings.heightPixels() / 2.0 - ray.getZ() * scale;
		if (!ToleranceMath.isInRange(x, 0, settings.widthPixels()) || !ToleranceMath.isInRange(y, 0, settings.heightPixels())) {
			return Optional.empty();
		}
		return Optional
			.of(measurement(target.classID(), target.confidence(), x, y, scale * target.widthMeters(), scale * target.heightMeters()));
	}

	private RawObjectDetection measurement(int id, double confidence, double x, double y, double width, double height) {
		double left = Math.max(0, x - width / 2);
		double right = Math.min(settings.widthPixels(), x + width / 2);
		double top = Math.max(0, y - height / 2);
		double bottom = Math.min(settings.heightPixels(), y + height / 2);
		var box = BoundingBox.fromEdges(left, top, right, bottom);
		double area = 100 * box.widthPixels() * box.heightPixels() / settings.widthPixels() / settings.heightPixels();
		double yaw = angle(x, settings.widthPixels());
		double pitch = angle(y, settings.heightPixels());
		Optional<String> label = config.model().classMapping().containsKey(id)
			? Optional.of(config.model().expectedLabel(id))
			: Optional.empty();
		return new RawObjectDetection(id, OptionalDouble.of(confidence), yaw, pitch, area, Optional.of(box), label);
	}

	private double angle(double pixel, int resolution) {
		return Math.atan2(resolution / 2.0 - pixel, settings.focalLengthPixels()) + settings.angleNoiseRadians() * random.nextGaussian();
	}

}
