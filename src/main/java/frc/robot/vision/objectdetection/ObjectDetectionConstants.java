package frc.robot.vision.objectdetection;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.RobotType;
import frc.robot.vision.cameras.limelight.LimelightObjectDetectionIO.Profile;
import frc.robot.vision.objectdetection.simulation.SimObjectDetectionIO.Settings;
import frc.robot.vision.objectdetection.simulation.SimObjectDetectionIO.Target;
import frc.robot.vision.objectdetection.simulation.SimObjectDetectionIO;
import frc.robot.vision.objectdetection.tracking.ObjectTracker;
import frc.robot.vision.objectdetection.tracking.ObjectTrackingConfig;
import frc.utils.TimedValue;
import frc.utils.alerts.Alert;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

import java.util.List;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.function.Supplier;

public final class ObjectDetectionConstants {

	// Register one method reference per calibrated camera, e.g. ObjectDetectionConstants::frontCamera.
	private static final List<Supplier<Camera>> CAMERAS = List.of();
	private static final Optional<ObjectTrackingConfig> TRACKING = Optional.empty();

	/** Only the selected IO is opened. Replay uses the camera name alone. */
	public record Camera(String name, ObjectDetectionConfig config, Supplier<ObjectDetectionIO> real, Supplier<ObjectDetectionIO> simulation) {

		ObjectDetectionIO open(RobotType mode) {
			return switch (mode) {
				case REAL -> real.get();
				case SIMULATION -> simulation.get();
				case REPLAY -> this::name;
			};
		}

	}

	private ObjectDetectionConstants() {}

	public static ObjectDetectionManager create(RobotType mode, Supplier<Optional<TimedValue<Pose2d>>> poseSample) {
		return create(mode, poseSample, timestamp -> Optional.empty());
	}

	public static ObjectDetectionManager create(
		RobotType mode,
		Supplier<Optional<TimedValue<Pose2d>>> poseSample,
		DoubleFunction<Optional<Pose2d>> estimatedPoseAt
	) {
		var manager = new ObjectDetectionManager(
			TimeUtil::getCurrentTimeSeconds,
			TRACKING.map(config -> ObjectTracker.fromSamples(config, poseSample, estimatedPoseAt))
		);
		registerCameras(manager, mode, CAMERAS);
		return manager;
	}

	public static Camera limelight(
		String name,
		ObjectDetectionConfig config,
		Profile profile,
		Settings simulation,
		DoubleFunction<List<Target>> scene
	) {
		profile.validate(config);
		return new Camera(name, config, () -> profile.open(name, config), () -> new SimObjectDetectionIO(name, config, simulation, scene));
	}

	public static void registerCameras(ObjectDetectionManager manager, RobotType mode, List<Supplier<Camera>> cameras) {
		for (int i = 0; i < cameras.size(); i++) {
			String name = "#" + i;
			try {
				Camera camera = cameras.get(i).get();
				name = camera.name();
				manager.addCamera(name, camera.config(), () -> camera.open(mode));
			} catch (RuntimeException exception) {
				String error = "Disabled detector " + name + " because " + exception;
				Logger.recordOutput("ObjectDetection/ConfigurationError/" + i, error);
				new Alert(Alert.AlertType.WARNING, error).report();
			}
		}
	}

}
