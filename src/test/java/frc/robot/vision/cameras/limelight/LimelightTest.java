package frc.robot.vision.cameras.limelight;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.vision.cameras.CameraMount;
import frc.robot.vision.cameras.limelight.inputs.MTInputsAutoLogged;
import frc.utils.angle2d.Angle2d;
import frc.utils.calibration.camera.CameraPoseCalibration;
import frc.utils.limelight.LimelightHelpers;
import frc.utils.math.StandardDeviations2D;
import org.littletonrobotics.junction.LogTable;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.junit.jupiter.params.provider.ValueSource;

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
		SimHooks.stepTiming(0.1);
	}

	@AfterEach
	void resumeClock() {
		SimHooks.resumeTiming();
	}

	@Test
	void elevatorHeightIsInterpolatedAtCaptureTime() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.2, 0, 0.5, Rotation3d.kZero));
		Limelight camera = new Limelight("limelight-moving", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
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
		assertArrayEquals(new double[6], publishedPose(camera), 1e-9);
	}

	@Test
	void delayedMegaTagFramesUseTheMountAtExposure() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.2, 0, 0.5, Rotation3d.kZero));
		Limelight camera = new Limelight("limelight-tags", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
		double start = Timer.getTimestamp();
		SimHooks.stepTiming(0.04);
		mount.set(new Pose3d(0.28, 0, 0.58, Rotation3d.kZero));
		camera.updateHardwareInputs();

		// At exposure the mount had extended 4 cm forward. At 90 degrees this offsets field Y.
		double[] frame = {2, 3.24, 0.54, 0, 0, 90, 20, 1, 0, 2, 1};
		long publishMicros = Math.round(Timer.getTimestamp() * 1e6);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, publishMicros);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_orb_wpiblue").set(frame, publishMicros);
		camera.updateMT1();
		camera.updateMT2();

		Pose2d expected = new Pose2d(2, 3, Rotation2d.fromDegrees(90));
		assertEquals(expected, camera.getIndependentRobotPose().orElseThrow().robotPose());
		assertTrue(camera.getOrientationRequiringRobotPose().isEmpty());
		assertEquals(start + 0.02, camera.getMT1RawData().timestampSeconds(), 1e-9);

		SimHooks.stepTiming(2.1);
		camera.updateHardwareInputs();
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@Test
	void rotatingMountUsesCaptureYawForMT1AndDoesNotSendMT2Orientation() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(Pose3d.kZero);
		Limelight camera = new Limelight("limelight-rotating", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.04);
		mount.set(new Pose3d(0, 0, 0, new Rotation3d(0, 0, Math.toRadians(20))));
		camera.updateHardwareInputs();
		camera.setRobotOrientation(new Rotation3d(0, 0, Math.toRadians(30)));
		assertEquals(0, LimelightHelpers.getLimelightNTDoubleArray(camera.getName(), "robot_orientation_set").length);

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
		connect(camera, LimelightPipeline.APRIL_TAG);
		double start = Timer.getTimestamp();
		SimHooks.stepTiming(0.04);
		mount.set(new Pose3d(0, 0.4, 1, new Rotation3d(0, 0, Math.PI / 2)));
		camera.updateHardwareInputs();

		double offset = 0.4 / Math.sqrt(2);
		Pose3d halfway = new Pose3d(offset, offset, 1, new Rotation3d(0, 0, Math.PI / 4));
		assertEquals(halfway, camera.getRobotRelativeCameraPoseAt(start + 0.02).orElseThrow());

		// The robot stays still while the camera turns around the robot's center.
		double[] frame = {2 + offset, 3 + offset, 1, 0, 0, 45, 20, 1, 0, 2, 1};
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
		connect(camera, LimelightPipeline.APRIL_TAG);
		assertEquals(Limelight.CameraType.MOVING, camera.getCameraType());
		assertArrayEquals(new double[] {0.1, -0.15, 0.25, 0, 0, 0}, publishedPose(camera), 1e-9);
		SimHooks.stepTiming(0.04);
		travel.set(0.4);
		camera.updateHardwareInputs();

		double forward = 0.2 * Math.cos(incline);
		double height = 0.2 * Math.sin(incline);
		Pose3d exposure = camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.02).orElseThrow();
		assertEquals(new Pose3d(0.1 + forward, 0.15, 0.25 + height, Rotation3d.kZero), exposure);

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
		connect(camera, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.04);
		angle.set(Math.toRadians(60));
		camera.updateHardwareInputs();

		double pitch = Math.toRadians(30);
		Pose3d atCapture = camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.02).orElseThrow();
		assertEquals(0.2 + 0.6 * Math.cos(pitch), atCapture.getX(), 1e-9);
		assertEquals(0.45 + 0.6 * Math.sin(pitch), atCapture.getZ(), 1e-9);
		assertEquals(Math.toRadians(-15), atCapture.getRotation().getY(), 1e-9);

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
		connect(camera, LimelightPipeline.APRIL_TAG);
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
		connect(first, LimelightPipeline.APRIL_TAG);
		Limelight second = new Limelight("limelight-right", "Vision", right, LimelightPipeline.APRIL_TAG);
		connect(second, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.04);
		position.set(new Pose3d(0, 0, 0.4, Rotation3d.kZero));
		first.updateHardwareInputs();
		double capture = Timer.getTimestamp() - 0.02;
		assertTrue(second.getRobotRelativeCameraPoseAt(capture).isEmpty());
		second.updateHardwareInputs();

		assertEquals(new Pose3d(0, 0.15, 0.2, Rotation3d.kZero), first.getRobotRelativeCameraPoseAt(capture).orElseThrow());
		assertEquals(new Pose3d(0, -0.15, 0.2, Rotation3d.kZero), second.getRobotRelativeCameraPoseAt(capture).orElseThrow());
	}

	@Test
	void tiltedElevatorProjectsFromItsHeightAtExposure() {
		Rotation3d downward = new Rotation3d(0, Math.PI / 4, 0);
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.3, 0.1, 0.9, downward));
		Limelight camera = new Limelight("limelight-tilted", "Vision", mount::get, LimelightPipeline.COLOR_DETECTION);
		connect(camera, LimelightPipeline.COLOR_DETECTION);
		SimHooks.stepTiming(0.1);
		mount.set(new Pose3d(0.3, 0.1, 1.1, downward));
		camera.updateHardwareInputs();

		Pose3d atCapture = camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.05).orElseThrow();
		Angle2d zero = new Angle2d();
		Translation3d target = ObjectDetectionMath.projectToHeight(atCapture, 0.2, zero, zero).orElseThrow();
		assertEquals(new Translation3d(1.1, 0.1, 0.2), target);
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
		connect(camera, pipeline);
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
		entry.set(target, published + 20_000);
		camera.updateNeuralDetection();
		camera.updateColorDetection();
		camera.updateNeuralDetection();
		camera.updateColorDetection();
		assertEquals(1, detections.get());
		assertEquals(3, samples.get());
	}

	@Test
	void noTagsCannotCreateAPoseFromMountMotion() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(Pose3d.kZero);
		Limelight camera = new Limelight("limelight-empty", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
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
		Limelight camera = new Limelight("limelight-ramp", "Vision", CameraMount.moving(mount.get(), mount::get), LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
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
		connect(camera, LimelightPipeline.APRIL_TAG);
		camera.updateHardwareInputs();

		assertEquals(Limelight.CameraType.STILL, camera.getCameraType());
		assertEquals(mount, camera.getRobotRelativeCameraPoseAt(-1).orElseThrow());
		assertEquals(mount, camera.getRobotRelativeCameraPose());
		assertArrayEquals(new double[] {0.3, -0.1, 0.5, 0, 0, 0}, publishedPose(camera), 1e-9);

		double[] frame = {2, 3, 0, 0, 0, 15, 20, 1, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame);
		camera.updateMT1();
		assertEquals(new Pose2d(2, 3, Rotation2d.fromDegrees(15)), camera.getIndependentRobotPose().orElseThrow().robotPose());
	}

	@Test
	void constructorNeverReadsAStaleEncoderOrSeedsHistory() {
		AtomicInteger reads = new AtomicInteger();
		Limelight camera = new Limelight("limelight-boot", "Vision", () -> {
			reads.incrementAndGet();
			return new Pose3d(0, 0, 1, Rotation3d.kZero);
		}, LimelightPipeline.APRIL_TAG);
		double boot = Timer.getTimestamp();
		assertEquals(0, reads.get());
		assertTrue(camera.getRobotRelativeCameraPoseAt(boot).isEmpty());
		SimHooks.stepTiming(0.02);
		connect(camera, LimelightPipeline.APRIL_TAG);
		assertEquals(1, reads.get());
		assertTrue(camera.getRobotRelativeCameraPoseAt(boot + 0.01).isEmpty());
		assertEquals(1, camera.getRobotRelativeCameraPose().getZ());
		assertArrayEquals(new double[6], publishedPose(camera), 1e-9);
	}

	@Test
	void fixedCameraConsumesEachMegaTagStreamOnceAndSendsYawRate() {
		Limelight camera = new Limelight("limelight-streams", "Vision", Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
		camera.setRobotOrientation(new Rotation3d(0, 0, Math.PI / 4), -110);
		assertArrayEquals(new double[] {45, -110, 0, 0, 0, 0},
			LimelightHelpers.getLimelightNTDoubleArray(camera.getName(), "robot_orientation_set"), 1e-9);
		double[] frame = {2, 3, 0, 0, 0, 45, 10, 1, 0, 2, 1};
		long published = nowMicros();
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		entry.set(frame, published);
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_orb_wpiblue").set(frame, published);
		camera.updateMT1();
		camera.updateMT2();
		assertTrue(camera.getIndependentRobotPose().isPresent());
		assertTrue(camera.getOrientationRequiringRobotPose().isPresent());

		SimHooks.stepTiming(0.02);
		camera.updateMT1();
		camera.updateMT2();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		assertTrue(camera.getOrientationRequiringRobotPose().isEmpty());
		// NetworkTables suppresses identical payloads. Vary X so only timestamps determine freshness.
		frame[0] = 1.9;
		entry.set(frame, published - 1);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isPresent());
	}

	@Test
	void pipelineChangeRejectsCachedAndInFlightFrames() {
		Limelight camera = new Limelight("limelight-pipeline", "Vision", Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
		double[] frame = {2, 3, 0, 0, 0, 10, 30, 1, 0, 2, 1};
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isPresent());
		camera.setPipeline(LimelightPipeline.COLOR_DETECTION);
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		SimHooks.stepTiming(0.02);
		camera.setPipeline(LimelightPipeline.APRIL_TAG);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		SimHooks.stepTiming(0.02);
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		SimHooks.stepTiming(0.02);
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isPresent());
	}

	@Test
	void disconnectRejectsFreshAndCachedFramesAndReconnectRestoresReference() {
		Pose3d reference = new Pose3d(0.2, 0.1, 0.5, new Rotation3d(0.1, 0.3, -0.4));
		Limelight camera = new Limelight("limelight-reboot", "Vision", reference, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
		double[] expected = {0.2, -0.1, 0.5, Math.toDegrees(0.1), -Math.toDegrees(0.3), Math.toDegrees(-0.4)};
		assertArrayEquals(expected, publishedPose(camera), 1e-9);
		SimHooks.stepTiming(0.6);
		double[] frame = {2, 3, 0, 0, 0, 10, 10, 1, 0, 2, 1};
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		LimelightHelpers.setCameraPose_RobotSpace(camera.getName(), 0, 0, 0, 0, 0, 0);
		SimHooks.stepTiming(0.02);
		LimelightHelpers.setLimelightNTDouble(camera.getName(), "hb", 1);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		assertArrayEquals(expected, publishedPose(camera), 1e-9);
		SimHooks.stepTiming(0.02);
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isPresent());
	}

	@Test
	void rawLogRoundTripCanBeReprocessedWithDifferentMountGeometry() {
		double[] frame = {2, 3, 0.7, 12, -15, 22, 20, 2, 0, 2, 1};
		MTInputsAutoLogged live = new MTInputsAutoLogged();
		live.read(new TimestampedDoubleArray(1_040_000, 0, frame), new Pose3d(0, 0, 0.2, Rotation3d.kZero));
		LogTable table = new LogTable(1_050_000);
		live.toLog(table);
		MTInputsAutoLogged replay = new MTInputsAutoLogged();
		replay.fromLog(table);
		assertEquals(1_040_000, replay.publishTimestampMicros);
		assertEquals(2, replay.getEstimate(false).tagCount());
		assertEquals(0.7, replay.rawPose.getZ());
		assertEquals(Math.toRadians(12), replay.rawPose.getRotation().getX(), 1e-9);
		assertEquals(Math.toRadians(-15), replay.rawPose.getRotation().getY(), 1e-9);
		double capture = replay.getEstimate(false).timestampSeconds();
		LimelightMount changed = new LimelightMount(CameraMount.moving(() -> new Pose3d(0, 0, 0.5, Rotation3d.kZero)));
		changed.update(1.0);
		changed.update(1.04);
		Pose3d corrected = LimelightMount.compensate(replay.rawPose, replay.referencePose, changed.getPoseAt(capture).orElseThrow());
		assertEquals(replay.rawPose.transformBy(new Transform3d(0, 0, -0.3, Rotation3d.kZero)), corrected);
		assertEquals(live.rawPose, replay.rawPose);
	}

	@Test
	void frameBeforeFirstSampleKeepsRawTagCount() {
		Limelight camera = new Limelight("limelight-early", "Vision", () -> Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
		double[] frame = {2, 3, 0.25, 10, 0, 5, 30, 3, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, nowMicros());
		camera.updateMT1();
		assertEquals(3, camera.getMT1RawData().tagCount());
		assertTrue(camera.getMT1RobotPose3d().isEmpty());
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@ParameterizedTest
	@ValueSource(doubles = {0, 45, 90, 110, 180})
	void movingCameraNeverUsesMT2EvenForYawOnlyOrInvertedMounts(double pitchDegrees) {
		Pose3d pose = new Pose3d(0, 0.15, 0.6, new Rotation3d(0, Math.toRadians(pitchDegrees), 0.3));
		Limelight camera = new Limelight("limelight-pitch-" + (int) pitchDegrees, "Vision", () -> pose, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
		SimHooks.stepTiming(0.04);
		double[] frame = {2, 3, 0, 0, 0, 30, 20, 1, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_orb_wpiblue").set(frame, nowMicros());
		camera.updateHardwareInputs();
		camera.setRobotOrientation(Rotation3d.kZero, 40);
		camera.updateMT2();
		assertTrue(camera.getOrientationRequiringRobotPose().isEmpty());
		assertTrue(camera.getMT2RobotPose3d().isEmpty());
		assertEquals(0, LimelightHelpers.getLimelightNTDoubleArray(camera.getName(), "robot_orientation_set").length);
		assertEquals(pose, camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.02).orElseThrow());
	}

	@Test
	void nearFloorFilterUsesTheCorrectedHeightAndTilt() {
		Limelight camera = new Limelight("limelight-floor", "Vision", () -> new Pose3d(0, 0, 1, Rotation3d.kZero), LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
		camera.setMT1PoseFilter(LimelightFilters.mt1NearFloor(camera, 0.15, Angle2d.fromDegrees(15)));
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		double[] frame = {2, 3, 1.05, 0, 0, 0, 10, 1, 0, 2, 1};
		SimHooks.stepTiming(0.02);
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertEquals(0.05, camera.getMT1RobotPose3d().orElseThrow().getZ(), 1e-9);
		assertTrue(camera.getIndependentRobotPose().isPresent());
		SimHooks.stepTiming(0.02);
		frame[2] = 1.5;
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		SimHooks.stepTiming(0.02);
		frame[2] = Math.cos(Math.toRadians(20)) * Math.cos(Math.toRadians(10));
		frame[3] = 20;
		frame[4] = 10;
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		Pose3d corrected = camera.getMT1RobotPose3d().orElseThrow();
		assertEquals(0, corrected.getZ(), 1e-9);
		assertEquals(Math.toRadians(20), corrected.getRotation().getX(), 1e-9);
		assertEquals(Math.toRadians(10), corrected.getRotation().getY(), 1e-9);
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@Test
	void speedLimitsUseTheCaptureIntervalAndUncertaintyUsesTheSameFrame() {
		AtomicReference<Pose3d> position = new AtomicReference<>(Pose3d.kZero);
		Limelight camera = new Limelight("limelight-speed", "Vision", position::get, LimelightPipeline.APRIL_TAG);
		connect(camera, LimelightPipeline.APRIL_TAG);
		camera.setMountSpeedLimits(1, 1);
		var zeros = new StandardDeviations2D();
		var ones = new StandardDeviations2D(1);
		var deviations = LimelightStdDevCalculations.getMT1StdDevsCalculation(camera, ones, ones, ones, zeros);
		assertTrue(Double.isFinite(deviations.get().xStandardDeviations()));
		camera.setMT1StdDevsCalculation(deviations);
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		double[] frame = {2, 3, 0, 0, 0, 0, 30, 2, 0, 3, 1};
		SimHooks.stepTiming(0.02);
		position.set(new Pose3d(0, 0, 0.1, Rotation3d.kZero));
		camera.updateHardwareInputs();
		SimHooks.stepTiming(0.02);
		position.set(new Pose3d(0, 0, 0.1, new Rotation3d(0, 0, 0.1)));
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		SimHooks.stepTiming(0.02);
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		SimHooks.stepTiming(0.02);
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertEquals(Math.exp(3) / 2, camera.getIndependentRobotPose().orElseThrow().stdDevs().xStandardDeviations(), 1e-9);
	}

	@Test
	void calibrationOnlyOverridesTheReferenceWhileRunning() {
		Limelight camera = new Limelight("limelight-calibration", "Vision", new Pose3d(0.1, 0.2, 0.3, Rotation3d.kZero), LimelightPipeline.APRIL_TAG);
		double[] original = publishedPose(camera);
		CameraPoseCalibration calibration = new CameraPoseCalibration(
			"Vision", camera.getName(), 10, 1, 0.5, new Pose3d(2, 2, 0.5, new Rotation3d(0, 0, Math.PI)), new Angle2d()
		);
		assertArrayEquals(original, publishedPose(camera));
		calibration.initialize();
		assertArrayEquals(new double[6], publishedPose(camera));
		calibration.end(true);
		assertArrayEquals(original, publishedPose(camera));
	}

	private static long nowMicros() {
		return Math.round(Timer.getTimestamp() * 1e6);
	}

	private static void connect(Limelight camera, LimelightPipeline pipeline) {
		LimelightHelpers.setLimelightNTDouble(camera.getName(), "getpipe", pipeline.getPipelineIndex());
		camera.updateHardwareInputs();
	}

	private static double[] publishedPose(Limelight camera) {
		return LimelightHelpers.getLimelightNTDoubleArray(camera.getName(), "camerapose_robotspace_set");
	}

}
