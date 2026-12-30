package frc.robot.vision.interfaces;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.DetectedObjectType;
import frc.robot.vision.objectdetection.ObjectDetectionFrame.ObjectBearing;
import frc.robot.vision.objectdetection.tracking.TrackedObject;

import java.util.Comparator;
import java.util.List;
import java.util.Optional;
import java.util.function.Predicate;
import java.util.stream.Stream;

/** Read-only snapshots. Visible positions are relative to the robot at capture time. */
@FunctionalInterface
public interface ObjectDetector {

	List<DetectedObjectObservation> getRobotRelativeObjectTranslations();

	default List<DetectedObjectObservation> getObservations() {
		return getRobotRelativeObjectTranslations();
	}

	private Stream<DetectedObjectObservation> visible(DetectedObjectType type) {
		return getObservations().stream().filter(observation -> type.equals(observation.type()));
	}

	default List<DetectedObjectObservation> getObservations(DetectedObjectType type) {
		return visible(type).toList();
	}

	default boolean hasObject(DetectedObjectType type) {
		return visible(type).findAny().isPresent();
	}

	default Optional<DetectedObjectObservation> select(
		DetectedObjectType type,
		Predicate<DetectedObjectObservation> filter,
		Comparator<DetectedObjectObservation> preference
	) {
		return visible(type).filter(filter).min(preference.thenComparing(o -> o.key().source()).thenComparingInt(o -> o.key().detectionIndex()));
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

	/** Simple detectors such as a color pipeline may provide positions alone. */
	default List<ObjectBearing> getBearings() {
		return List.of();
	}

	default List<ObjectBearing> getClusters() {
		return List.of();
	}

	default List<TrackedObject> getTrackedObjects() {
		return List.of();
	}

	private Stream<TrackedObject> tracked(DetectedObjectType type) {
		return getTrackedObjects().stream().filter(track -> track.type().equals(type));
	}

	default List<TrackedObject> getTrackedObjects(DetectedObjectType type) {
		return tracked(type).toList();
	}

	default Optional<TrackedObject> getObjectByID(int id) {
		return getTrackedObjects().stream().filter(track -> track.id() == id).findFirst();
	}

	/** Confirmed, unexpired tracks in the current robot axes. May include a temporarily occluded object. */
	default Optional<TrackedObject> getClosestObject(DetectedObjectType type) {
		return tracked(type).min(
			Comparator.comparingDouble((TrackedObject track) -> track.robotRelativePosition().getNorm()).thenComparingInt(TrackedObject::id)
		);
	}

}
