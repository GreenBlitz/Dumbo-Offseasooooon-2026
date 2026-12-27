package frc.robot.vision.interfaces;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.observations.ObjectBearing;
import frc.robot.vision.objectdetection.observations.TrackedObject;

import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import java.util.function.Predicate;

/** Read-only snapshots. Visible positions are relative to the robot at capture time. */
public interface ObjectDetector {

	List<DetectedObjectObservation> getRobotRelativeObjectTranslations();

	default List<DetectedObjectObservation> getObservations() {
		return getRobotRelativeObjectTranslations();
	}

	default List<DetectedObjectObservation> getObservations(DetectedObjectType type) {
		return getRobotRelativeObjectTranslations().stream().filter(observation -> type.equals(observation.type())).toList();
	}

	default boolean hasObject(DetectedObjectType type) {
		return getRobotRelativeObjectTranslations().stream().anyMatch(observation -> type.equals(observation.type()));
	}

	default Optional<DetectedObjectObservation> select(
		DetectedObjectType type,
		Predicate<DetectedObjectObservation> filter,
		Comparator<DetectedObjectObservation> preference
	) {
		return getRobotRelativeObjectTranslations().stream()
			.filter(observation -> type.equals(observation.type()))
			.filter(filter)
			.min(preference.thenComparing(o -> o.key().source()).thenComparingInt(o -> o.key().detectionIndex()));
	}

	default Optional<DetectedObjectObservation> getClosestVisible(DetectedObjectType type, Translation2d reference) {
		return select(
			type,
			observation -> true,
			Comparator.comparingDouble(o -> o.robotRelativeObjectTranslation().toTranslation2d().getDistance(reference))
		);
	}

	default Optional<DetectedObjectObservation> getLeftmost(DetectedObjectType type) {
		return select(type, observation -> true, Comparator.comparingDouble(o -> -o.robotRelativeObjectTranslation().getY()));
	}

	default Optional<DetectedObjectObservation> getRightmost(DetectedObjectType type) {
		return select(type, observation -> true, Comparator.comparingDouble(o -> o.robotRelativeObjectTranslation().getY()));
	}

	default Optional<DetectedObjectObservation> getLargestInView(DetectedObjectType type, String source) {
		return select(
			type,
			o -> source.equals(o.key().source()),
			Comparator.comparingDouble(DetectedObjectObservation::areaPercentage).reversed()
		);
	}

	/** The manager owns camera bearings, groups and optional tracking. Commands cannot poll cameras or mutate tracks. */
	interface Managed extends ObjectDetector {

		List<ObjectBearing> getBearings();

		List<ObjectBearing> getClusters();

		List<TrackedObject> getTrackedObjects();

		default List<TrackedObject> getTrackedObjects(DetectedObjectType type) {
			return getTrackedObjects().stream().filter(track -> track.type().equals(type)).toList();
		}

		default Optional<TrackedObject> getObjectByID(int id) {
			return getTrackedObjects().stream().filter(track -> track.id() == id).findFirst();
		}

		/** Confirmed, unexpired tracks in the current robot axes. May include a temporarily occluded object. */
		default Optional<TrackedObject> getClosestObject(DetectedObjectType type) {
			return getTrackedObjects(type).stream()
				.min(
					Comparator.comparingDouble((TrackedObject track) -> track.robotRelativePosition().getNorm())
						.thenComparingInt(TrackedObject::id)
				);
		}

	}

}
