package frc.robot.vision.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.RobotType;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO;
import frc.robot.vision.objectdetection.ObjectDetectionManager.Source;
import frc.robot.vision.objectdetection.calculations.ApparentSizePositionCalculator;
import frc.robot.vision.objectdetection.configuration.ObjectDetectionConfig;
import frc.robot.vision.objectdetection.configuration.ObjectModelConfig;
import frc.robot.vision.objectdetection.configuration.ObjectTrackingConfig;
import frc.robot.vision.objectdetection.interfaces.ObjectDetectionIO;
import frc.robot.vision.objectdetection.tracking.DefaultObjectTracker;
import frc.utils.alerts.Alert;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Optional;
import java.util.function.BiFunction;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;

public final class ObjectDetectionConstants {

	/** Delay construction so one bad calibration cannot prevent the other cameras or the robot from starting. */
	public record Camera(
		String name,
		Supplier<ObjectDetectionConfig> config,
		BiFunction<String, ObjectDetectionConfig, ObjectDetectionIO> real,
		BiFunction<String, ObjectDetectionConfig, ObjectDetectionIO> simulation
	) {}

	private record ReplayIO(String name) implements ObjectDetectionIO {

		@Override
		public String getName() {
			return name;
		}

		@Override
		public void updateInputs(ObjectDetectionInputs inputs) {
			// AdvantageKit fills the inputs from the original camera's log path in processInputs.
		}

	}

	private ObjectDetectionConstants() {}

	public static ObjectDetectionManager create(RobotType mode, DoubleFunction<Optional<Pose2d>> poseAt) {
		// Register dedicated detector cameras here once the season's model, mount and pipeline are calibrated.
		List<Camera> cameras = List.of();
		Optional<ObjectTrackingConfig> tracking = Optional.empty();
		return new ObjectDetectionManager(
			createSources(mode, cameras),
			TimeUtil::getCurrentTimeSeconds,
			tracking.map(config -> new DefaultObjectTracker(config, poseAt))
		);
	}

	public static Camera limelight(
		String name,
		Supplier<ObjectDetectionConfig> config,
		Supplier<LimelightObjectDetectionIO.Profile> profile,
		BiFunction<String, ObjectDetectionConfig, ObjectDetectionIO> simulation
	) {
		return new Camera(name, config, (cameraName, settings) -> {
			var wire = profile.get();
			if (wire.maxDetections() != settings.limits().maximumDetections()) {
				throw new IllegalArgumentException("Limelight and processing detection limits disagree");
			}
			if (
				settings.calculator() instanceof ApparentSizePositionCalculator calibration
					&& (calibration.imageWidth() != wire.imageWidthPixels() || calibration.imageHeight() != wire.imageHeightPixels())
			) {
				throw new IllegalArgumentException("Apparent-size calibration must match the detector image resolution");
			}
			return new LimelightObjectDetectionIO(cameraName, wire);
		}, simulation);
	}

	public static List<Source> createSources(RobotType mode, List<Camera> cameras) {
		var sources = new ArrayList<Source>();
		var types = new HashSet<DetectedObjectType>();
		var names = new HashSet<String>();
		for (Camera camera : cameras) {
			String name = camera.name();
			try {
				if (name == null || name.isBlank() || name.contains("/") || names.contains(name)) {
					throw new IllegalArgumentException("Invalid or duplicate camera name");
				}
				var config = camera.config().get();
				for (var type : config.model().classMapping().values()) {
					ObjectModelConfig.validateType(types, type);
				}
				var io = switch (mode) {
					case REAL -> camera.real().apply(name, config);
					case SIMULATION -> camera.simulation().apply(name, config);
					case REPLAY -> new ReplayIO(name);
				};
				if (!name.equals(io.getName())) {
					throw new IllegalArgumentException("IO name does not match camera name");
				}
				sources.add(new Source(io, config));
				types.addAll(config.model().classMapping().values());
				names.add(name);
				Logger.recordOutput("ObjectDetection/Cameras/" + name + "/Model", config.model().modelName());
			} catch (RuntimeException exception) {
				String error = "Disabled detector " + name + " because " + exception;
				Logger.recordOutput("ObjectDetection/ConfigurationError/" + cameras.indexOf(camera), error);
				new Alert(Alert.AlertType.WARNING, error).report();
			}
		}
		return List.copyOf(sources);
	}

}
