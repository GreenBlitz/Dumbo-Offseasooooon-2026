package frc.robot.vision.objectdetection.interfaces;

import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.objectdetection.observations.TrackedObject;

import java.util.List;

public interface ObjectTracker {

	/** Called once per loop, including empty loops. Only newly accepted observations belong here. */
	void update(double nowSeconds, List<DetectedObjectObservation> observations);

	List<TrackedObject> getTrackedObjects();

	void remove(int id);

	void reset();

}
