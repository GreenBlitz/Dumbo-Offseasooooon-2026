package frc.robot.vision.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.RobotType;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.Profile;
import frc.robot.vision.objectdetection.ObjectDetectionManager.Source;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig;
import frc.robot.vision.objectdetection.configuration.ObjectModelConfig;
import frc.robot.vision.objectdetection.configuration.ObjectTrackingConfig;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO;
import frc.robot.vision.objectdetection.simulation.SimObjectDetectionIO;
import frc.robot.vision.objectdetection.simulation.SimObjectDetectionIO.Settings;
import frc.robot.vision.objectdetection.simulation.SimObjectDetectionIO.Target;
import frc.robot.vision.objectdetection.tracking.DefaultObjectTracker;
import frc.utils.TimedValue;
import frc.utils.alerts.Alert;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;

public final class ObjectDetectionConstants {

	/** Only the selected IO is opened. Replay uses the camera name alone. */
	public record Camera(String name, ObjectDetectionConfig config, Supplier<ObjectDetectionIO> real, Supplier<ObjectDetectionIO> simulation) {

		private Source open(RobotType mode) {
			ObjectDetectionIO io = switch (mode) {
				case REAL -> real.get();
				case SIMULATION -> simulation.get();
				case REPLAY -> this::name;
			};
			if (!name.equals(io.getName())) {
				throw new IllegalArgumentException("IO name does not match camera name");
			}
			return new Source(io, config);
		}

	}

	private ObjectDetectionConstants() {}

	public static ObjectDetectionManager create(RobotType mode, Supplier<Optional<TimedValue<Pose2d>>> poseSample) {
		// Register one method reference per calibrated camera, e.g. ObjectDetectionConstants::frontCamera.
		List<Supplier<Camera>> cameras = List.of();
		Optional<ObjectTrackingConfig> tracking = Optional.empty();
		return new ObjectDetectionManager(
			createSources(mode, cameras),
			TimeUtil::getCurrentTimeSeconds,
			tracking.map(config -> DefaultObjectTracker.fromSamples(config, poseSample))
		);
	}

	public static Camera limelight(
		String name,
		ObjectDetectionConfig config,
		Profile profile,
		Settings simulation,
		DoubleFunction<List<Target>> scene
	) {
		return new Camera(name, config, () -> {
			if (profile.maxDetections() != config.limits().maximumDetections()) {
				throw new IllegalArgumentException("Limelight and processing detection limits disagree");
			}
			config.validateResolution(profile.imageWidthPixels(), profile.imageHeightPixels());
			return new LimelightObjectDetectionIO(name, profile);
		}, () -> new SimObjectDetectionIO(name, config, simulation, scene));
	}

	public static List<Source> createSources(RobotType mode, List<Supplier<Camera>> cameras) {
		var sources = new LinkedHashMap<String, Source>();
		Map<String, DetectedObjectType> types = Map.of();
		for (int i = 0; i < cameras.size(); i++) {
			String name = "#" + i;
			try {
				Camera camera = cameras.get(i).get();
				name = ObjectDetectionIO.validateName(camera.name());
				if (sources.containsKey(name)) {
					throw new IllegalArgumentException("Duplicate camera name");
				}
				var model = camera.config().model();
				var definitions = ObjectModelConfig.mergeTypes(types, model.classMapping().values());
				sources.put(name, camera.open(mode));
				types = definitions;
				Logger.recordOutput("ObjectDetection/Cameras/" + name + "/Model", model.modelName());
			} catch (RuntimeException exception) {
				String error = "Disabled detector " + name + " because " + exception;
				Logger.recordOutput("ObjectDetection/ConfigurationError/" + i, error);
				new Alert(Alert.AlertType.WARNING, error).report();
			}
		}
		return List.copyOf(sources.values());
	}

}
