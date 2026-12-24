package frc.robot.vision.cameras;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.interpolation.Interpolatable;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

/**
 * A path from the robot origin to the camera lens in WPILib coordinates (forward, left, up). Each transform is relative to the preceding frame.
 * Start at the base, append measured joint motions and finish with the camera's rigid mounting offset.
 *
 * <pre>
 *
 * Supplier&lt;Transform3d&gt; rotation = () -> new Transform3d(0, 0, 0, new Rotation3d(0, -arm.getPosition().getRadians(), 0));
 * CameraMount camera = CameraMount.fixed(pivotPose).then(rotation).then(armToLens);
 * </pre>
 *
 * Here the arm starts along local +X and a positive encoder angle raises it. For an inclined slide, point the base's +X along the rail and
 * supply a translation along local +X using measured carriage travel in meters.
 */
public final class CameraMount {

	private final List<Supplier<Pose3d>> links;
	private final boolean moving;
	private final Pose3d reference;

	private CameraMount(List<Supplier<Pose3d>> links, boolean moving, Pose3d reference) {
		this.links = links;
		this.moving = moving;
		this.reference = reference;
	}

	public static CameraMount fixed(Pose3d robotRelativePose) {
		return new CameraMount(List.of(() -> robotRelativePose), false, robotRelativePose);
	}

	/** Use a measured robot-relative pose directly, or extend it with more local transforms. */
	public static CameraMount moving(Supplier<Pose3d> robotRelativePose) {
		return moving(Pose3d.kZero, robotRelativePose);
	}

	/** Provide a known nominal pose when the moving base has a fixed nonzero pitch or roll. */
	public static CameraMount moving(Pose3d reference, Supplier<Pose3d> robotRelativePose) {
		return new CameraMount(List.of(robotRelativePose), true, reference);
	}

	/** Fixed offsets with every supplied joint at identity. No sensors are read at construction. */
	public Pose3d getReferencePose() {
		return reference;
	}

	/** Append a constant offset in the current local frame, leaving the original path unchanged. */
	public CameraMount then(Transform3d offset) {
		Pose3d localPose = new Pose3d(offset.getTranslation(), offset.getRotation());
		return append(() -> localPose, moving, reference.transformBy(offset));
	}

	/** Append a measured motion, such as rotation about a pivot or travel along a rail. */
	public CameraMount then(Supplier<Transform3d> motion) {
		return append(() -> {
			Transform3d transform = motion.get();
			return new Pose3d(transform.getTranslation(), transform.getRotation());
		}, true, reference);
	}

	private CameraMount append(Supplier<Pose3d> link, boolean moving, Pose3d reference) {
		List<Supplier<Pose3d>> path = new ArrayList<>(links);
		path.add(link);
		return new CameraMount(path, moving, reference);
	}

	public boolean isMoving() {
		return moving;
	}

	/** Read each joint once. Looking up an older frame never reads live sensors. */
	public Sample sample() {
		Pose3d[] poses = new Pose3d[links.size()];
		for (int i = 0; i < poses.length; i++) {
			poses[i] = links.get(i).get();
		}
		return new Sample(poses);
	}

	public static final class Sample implements Interpolatable<Sample> {

		private final Pose3d[] poses;

		private Sample(Pose3d[] poses) {
			this.poses = poses;
		}

		public Pose3d getPose() {
			Pose3d pose = poses[0];
			for (int i = 1; i < poses.length; i++) {
				pose = pose.transformBy(new Transform3d(poses[i].getTranslation(), poses[i].getRotation()));
			}
			return pose;
		}

		@Override
		public Sample interpolate(Sample end, double t) {
			// A wrist can cancel the arm's rotation while the lens still travels in an arc.
			Pose3d[] result = new Pose3d[poses.length];
			for (int i = 0; i < poses.length; i++) {
				result[i] = poses[i] == end.poses[i] ? poses[i] : poses[i].interpolate(end.poses[i], t);
			}
			return new Sample(result);
		}

	}

}
