package frc.robot.vision.cameras.limelight;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.vision.cameras.CameraMount;
import frc.utils.angle2d.Angle2d;
import frc.utils.limelight.LimelightHelpers;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;

import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class LimelightTest {

	@BeforeEach
	void pauseClock() {
		HAL.initialize(500, 0);
		SimHooks.pauseTiming();
	}

	@AfterEach
	void resumeClock() {
		SimHooks.resumeTiming();
	}

	@Test
	void elevatorHeightIsInterpolatedAtCaptureTime() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.2, 0, 0.5, Rotation3d.kZero));
		Limelight camera = new Limelight("limelight-moving", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		assertEquals(Limelight.CameraType.MOVING, camera.getCameraType());
		double start = Timer.getTimestamp();

		SimHooks.stepTiming(0.02);
		mount.set(new Pose3d(0.2, 0, 0.54, Rotation3d.kZero));
		camera.updateHardwareInputs();

		assertEquals(mount.get(), camera.getRobotRelativeCameraPose());
		double[] target = new double[LimelightTarget2dValues.AMOUNT_OF_TARGET2D_VALUES];
		target[2] = 7;
		target[3] = 3;
		long published = Math.round(Timer.getTimestamp() * 1e6);
		SimHooks.stepTiming(0.02);
		double capture = LimelightTarget2dValues.fromArray(target).getCaptureTimestampSeconds(published);
		assertEquals(start + 0.01, capture, 1e-9);
		assertEquals(0.52, camera.getRobotRelativeCameraPoseAt(capture).orElseThrow().getZ(), 1e-9);
		assertTrue(camera.getRobotRelativeCameraPoseAt(start - 0.01).isEmpty());
		assertTrue(camera.getRobotRelativeCameraPoseAt(start + 0.03).isEmpty());
		assertArrayEquals(new double[] {0.2, 0, 0.5, 0, 0, 0}, publishedPose(camera), 1e-9);
	}

	@Test
	void delayedMegaTagFramesUseTheMountAtExposure() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.2, 0, 0.5, Rotation3d.kZero));
		Limelight camera = new Limelight("limelight-tags", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		double start = Timer.getTimestamp();
		SimHooks.stepTiming(0.04);
		mount.set(new Pose3d(0.28, 0, 0.58, Rotation3d.kZero));
		camera.updateHardwareInputs();

		// At exposure the mount had extended 4 cm forward. At 90 degrees this offsets field Y.
		double[] frame = {2, 3.04, 0.04, 0, 0, 90, 20, 1, 0, 2, 1};
		long publishMicros = Math.round(Timer.getTimestamp() * 1e6);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, publishMicros);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_orb_wpiblue").set(frame, publishMicros);
		camera.updateMT1();
		camera.updateMT2();

		Pose2d expected = new Pose2d(2, 3, Rotation2d.fromDegrees(90));
		assertEquals(expected, camera.getIndependentRobotPose().orElseThrow().robotPose());
		assertEquals(expected, camera.getOrientationRequiringRobotPose().orElseThrow().robotPose());
		assertEquals(start + 0.02, camera.getMT1RawData().timestampSeconds(), 1e-9);

		SimHooks.stepTiming(2.1);
		camera.updateHardwareInputs();
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@Test
	void rotatingMountUsesCaptureYawForVisionAndCurrentYawForOrientation() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(Pose3d.kZero);
		Limelight camera = new Limelight("limelight-rotating", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.04);
		mount.set(new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.toRadians(20))));
		camera.updateHardwareInputs();
		camera.setRobotOrientation(new Rotation3d(0, 0, Math.toRadians(30)));
		assertEquals(50, LimelightHelpers.getLimelightNTDoubleArray(camera.getName(), "robot_orientation_set")[0], 1e-9);

		double[] frame = {2, 3, 0, 0, 0, 40, 20, 1, 0, 2, 1};
		long publishMicros = Math.round(Timer.getTimestamp() * 1e6);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, publishMicros);
		camera.updateMT1();
		assertEquals(30, camera.getIndependentRobotPose().orElseThrow().robotPose().getRotation().getDegrees(), 1e-9);
	}

	@Test
	void turretCameraFollowsAnArcBetweenSamples() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.4, 0, 1, Rotation3d.kZero));
		Limelight camera = new Limelight("limelight-turret", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		double start = Timer.getTimestamp();
		SimHooks.stepTiming(0.04);
		mount.set(new Pose3d(0, -0.4, 1, new Rotation3d(0, 0, Math.PI / 2)));
		camera.updateHardwareInputs();

		double offset = 0.4 / Math.sqrt(2);
		Pose3d halfway = new Pose3d(offset, -offset, 1, new Rotation3d(0, 0, Math.PI / 4));
		assertEquals(halfway, camera.getRobotRelativeCameraPoseAt(start + 0.02).orElseThrow());

		// The robot stays still while the camera turns around the robot's center.
		double[] frame = {2, 3, 0, 0, 0, 45, 20, 1, 0, 2, 1};
		long published = Math.round(Timer.getTimestamp() * 1e6);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, published);
		camera.updateMT1();
		assertEquals(new Pose2d(2, 3, Rotation2d.kZero), camera.getIndependentRobotPose().orElseThrow().robotPose());
	}

	@Test
	void inclinedRailChangesBothForwardOffsetAndHeightWithoutTiltingTheLens() {
		double incline = Math.toRadians(30);
		AtomicReference<Double> travel = new AtomicReference<>(0.0);
		CameraMount rail = CameraMount.fixed(new Pose3d(0.1, 0.15, 0.25, new Rotation3d(0, -incline, 0)));
		CameraMount mount = rail
			.then(() -> new Transform3d(travel.get(), 0, 0, Rotation3d.kZero))
			.then(new Transform3d(0, 0, 0, new Rotation3d(0, incline, 0)));
		Limelight camera = new Limelight("limelight-rail", "Vision", mount, LimelightPipeline.APRIL_TAG);
		assertEquals(Limelight.CameraType.MOVING, camera.getCameraType());
		assertArrayEquals(new double[] {0.1, -0.15, 0.25, 0, 0, 0}, publishedPose(camera), 1e-9);
		SimHooks.stepTiming(0.04);
		travel.set(0.4);
		camera.updateHardwareInputs();

		double forward = 0.2 * Math.cos(incline);
		double height = 0.2 * Math.sin(incline);
		Pose3d exposure = camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.02).orElseThrow();
		assertEquals(new Pose3d(0.1 + forward, -0.15, 0.25 + height, Rotation3d.kZero), exposure);

		double[] frame = {2 + forward, 3, height, 0, 0, 0, 20, 1, 0, 2, 1};
		long published = Math.round(Timer.getTimestamp() * 1e6);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, published);
		camera.updateMT1();
		assertEquals(new Pose2d(2, 3, Rotation2d.kZero), camera.getIndependentRobotPose().orElseThrow().robotPose());
	}

	@Test
	void armRotatesAroundItsPivotWithAFixedCameraBracket() {
		AtomicReference<Double> angle = new AtomicReference<>(0.0);
		CameraMount mount = CameraMount.fixed(new Pose3d(0.2, 0, 0.45, Rotation3d.kZero))
			.then(() -> new Transform3d(0, 0, 0, new Rotation3d(0, -angle.get(), 0)))
			.then(new Transform3d(0.6, 0, 0, new Rotation3d(0, Math.toRadians(15), 0)));
		Limelight camera = new Limelight("limelight-arm", "Vision", mount, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.04);
		angle.set(Math.toRadians(60));
		camera.updateHardwareInputs();

		double pitch = Math.toRadians(30);
		Pose3d atCapture = camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.02).orElseThrow();
		assertEquals(0.2 + 0.6 * Math.cos(pitch), atCapture.getX(), 1e-9);
		assertEquals(0.45 + 0.6 * Math.sin(pitch), atCapture.getZ(), 1e-9);
		assertEquals(Math.toRadians(15), atCapture.getRotation().getY(), 1e-9);

		// With the initial calibration the camera reports a rotation about the offset pivot.
		double dx = 0.2 - (0.2 * Math.cos(pitch) - 0.45 * Math.sin(pitch));
		double dz = 0.45 - (0.2 * Math.sin(pitch) + 0.45 * Math.cos(pitch));
		double[] frame = {2 + dx, 3, dz, 0, -30, 0, 20, 1, 0, 2, 1};
		long published = Math.round(Timer.getTimestamp() * 1e6);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, published);
		camera.updateMT1();
		assertEquals(new Pose2d(2, 3, Rotation2d.kZero), camera.getIndependentRobotPose().orElseThrow().robotPose());
	}

	@Test
	void levelingWristKeepsTheLensLevelWhileTheArmFollowsAnArc() {
		AtomicReference<Double> arm = new AtomicReference<>(0.0);
		AtomicReference<Double> wrist = new AtomicReference<>(0.0);
		CameraMount mount = CameraMount.fixed(Pose3d.kZero)
			.then(() -> new Transform3d(0, 0, 0, new Rotation3d(0, -arm.get(), 0)))
			.then(new Transform3d(1, 0, 0, Rotation3d.kZero))
			.then(() -> new Transform3d(0, 0, 0, new Rotation3d(0, wrist.get(), 0)))
			.then(new Transform3d(0.1, 0, 0, Rotation3d.kZero));
		Limelight camera = new Limelight("limelight-wrist", "Vision", mount, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.04);
		arm.set(Math.PI / 2);
		wrist.set(Math.PI / 2);
		camera.updateHardwareInputs();

		// Interpolating just the final camera poses would put the wrist at (0.5, 0, 0.5), inside the arm's arc.
		double half = Math.sqrt(0.5);
		Pose3d halfway = new Pose3d(half + 0.1, 0, half, Rotation3d.kZero);
		assertEquals(halfway, camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.02).orElseThrow());
		assertEquals(new Pose3d(0.1, 0, 1, Rotation3d.kZero), camera.getRobotRelativeCameraPose());
	}

	@Test
	void camerasOnASharedMechanismKeepSeparateBracketsAndHistories() {
		AtomicReference<Pose3d> position = new AtomicReference<>(Pose3d.kZero);
		CameraMount carriage = CameraMount.moving(position::get);
		CameraMount left = carriage.then(new Transform3d(0, 0.15, 0, Rotation3d.kZero));
		CameraMount right = carriage.then(new Transform3d(0, -0.15, 0, Rotation3d.kZero));
		Limelight first = new Limelight("limelight-left", "Vision", left, LimelightPipeline.APRIL_TAG);
		Limelight second = new Limelight("limelight-right", "Vision", right, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.04);
		position.set(new Pose3d(0, 0, 0.4, Rotation3d.kZero));
		first.updateHardwareInputs();
		double capture = Timer.getTimestamp() - 0.02;
		assertTrue(second.getRobotRelativeCameraPoseAt(capture).isEmpty());
		second.updateHardwareInputs();

		assertEquals(new Pose3d(0, -0.15, 0.2, Rotation3d.kZero), first.getRobotRelativeCameraPoseAt(capture).orElseThrow());
		assertEquals(new Pose3d(0, 0.15, 0.2, Rotation3d.kZero), second.getRobotRelativeCameraPoseAt(capture).orElseThrow());
	}

	@Test
	void tiltedElevatorProjectsFromItsHeightAtExposure() {
		Rotation3d downward = new Rotation3d(0, -Math.PI / 4, 0);
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.3, 0.1, 0.9, downward));
		Limelight camera = new Limelight("limelight-tilted", "Vision", mount::get, LimelightPipeline.COLOR_DETECTION);
		SimHooks.stepTiming(0.1);
		mount.set(new Pose3d(0.3, 0.1, 1.1, downward));
		camera.updateHardwareInputs();

		Pose3d atCapture = camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.05).orElseThrow();
		Angle2d zero = new Angle2d();
		Translation3d target = ObjectDetectionMath.projectToHeight(atCapture, 0.2, zero, zero).orElseThrow();
		assertEquals(new Translation3d(1.1, -0.1, 0.2), target);
	}

	@Test
	void rolledCameraUsesBothImageAxesAndRejectsRaysThatMiss() {
		Pose3d sideways = new Pose3d(0, 0, 1, new Rotation3d(Math.PI / 2, 0, 0));
		Angle2d zero = new Angle2d();
		Angle2d right = Angle2d.fromDegrees(45);
		assertEquals(new Translation3d(1, 0, 0), ObjectDetectionMath.projectToHeight(sideways, 0, right, zero).orElseThrow());
		assertTrue(ObjectDetectionMath.projectToHeight(sideways, 0, zero, zero).isEmpty());
		assertTrue(ObjectDetectionMath.projectToHeight(sideways, 0, right.unaryMinus(), zero).isEmpty());
	}

	@ParameterizedTest
	@EnumSource(value = LimelightPipeline.class, names = {"COLOR_DETECTION", "NEURAL_DETECTION"})
	void detectionPipelinesRejectFramesOutsideMountHistory(LimelightPipeline pipeline) {
		AtomicInteger samples = new AtomicInteger();
		Limelight camera = new Limelight("limelight-" + pipeline.name(), "Vision", () -> {
			samples.incrementAndGet();
			return Pose3d.kZero;
		}, pipeline);
		SimHooks.stepTiming(0.04);
		camera.updateHardwareInputs();
		AtomicInteger detections = new AtomicInteger();
		// Count frames before object classification, which depends on the robot's configured object types.
		camera.setColorDetectionFilter(target -> {
			detections.incrementAndGet();
			return false;
		});
		camera.setNeuralDetectionFilter(target -> {
			detections.incrementAndGet();
			return false;
		});
		LimelightHelpers.setLimelightNTDoubleArray(camera.getName(), "rawtargets", new double[3]);
		LimelightHelpers.setLimelightNTDoubleArray(camera.getName(), "rawdetections", new double[12]);
		double[] target = new double[LimelightTarget2dValues.AMOUNT_OF_TARGET2D_VALUES];
		target[0] = 1;
		target[1] = 1;
		target[2] = 35;
		target[3] = 10;
		long published = Math.round(Timer.getTimestamp() * 1e6);
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "t2d");
		entry.set(target, published);
		SimHooks.stepTiming(0.02);
		camera.updateHardwareInputs();
		camera.updateNeuralDetection();
		camera.updateColorDetection();
		assertEquals(0, detections.get());

		target[2] = 15;
		entry.set(target, published);
		camera.updateNeuralDetection();
		camera.updateColorDetection();
		assertEquals(1, detections.get());
		assertEquals(3, samples.get());
	}

	@Test
	void noTagsCannotCreateAPoseFromMountMotion() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(Pose3d.kZero);
		Limelight camera = new Limelight("limelight-empty", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.04);
		mount.set(new Pose3d(0.1, 0, 0.2, Rotation3d.kZero));
		camera.updateHardwareInputs();
		double[] emptyFrame = new double[11];
		emptyFrame[6] = 20;
		long published = Math.round(Timer.getTimestamp() * 1e6);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(emptyFrame, published);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@Test
	void elevatorOnARampKeepsHeightAndPitchUntilTheFinalProjection() {
		// Both positions have the same pitch. The tilted robot makes the elevator's vertical travel affect field X.
		Rotation3d pitch = new Rotation3d(0, -Math.PI / 6, 0);
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.2, 0.05, 0.5, pitch));
		Limelight camera = new Limelight("limelight-ramp", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.1);
		mount.set(new Pose3d(0.2, 0.05, 0.7, pitch));
		camera.updateHardwareInputs();

		// The 10 cm of travel at exposure projects to 5 cm along X at a robot pitch of 30 degrees.
		double[] frame = {2.05, 3, Math.sqrt(3) * 0.05, 0, 30, 0, 50, 1, 0, 2, 1};
		long published = Math.round(Timer.getTimestamp() * 1e6);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, published);
		camera.updateMT1();
		assertEquals(new Pose2d(2, 3, Rotation2d.kZero), camera.getIndependentRobotPose().orElseThrow().robotPose());
	}

	@Test
	void fixedMountKeepsItsCalibration() {
		Pose3d mount = new Pose3d(0.3, 0.1, 0.5, Rotation3d.kZero);
		Limelight camera = new Limelight("limelight-fixed", "Vision", mount, LimelightPipeline.APRIL_TAG);
		camera.updateHardwareInputs();

		assertEquals(Limelight.CameraType.STILL, camera.getCameraType());
		assertEquals(mount, camera.getRobotRelativeCameraPoseAt(-1).orElseThrow());
		assertEquals(mount, camera.getRobotRelativeCameraPose());
		assertArrayEquals(new double[] {0.3, 0.1, 0.5, 0, 0, 0}, publishedPose(camera), 1e-9);

		double[] frame = {2, 3, 0, 0, 0, 15, 20, 1, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame);
		camera.updateMT1();
		assertEquals(new Pose2d(2, 3, Rotation2d.fromDegrees(15)), camera.getIndependentRobotPose().orElseThrow().robotPose());
	}

	private static double[] publishedPose(Limelight camera) {
		return LimelightHelpers.getLimelightNTDoubleArray(camera.getName(), "camerapose_robotspace_set");
	}

}
