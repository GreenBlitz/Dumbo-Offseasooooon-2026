package frc.robot.vision.cameras.limelight;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.vision.cameras.limelight.inputs.MovingMT1InputsAutoLogged;
import frc.utils.angle2d.Angle2d;
import frc.utils.limelight.LimelightHelpers;
import org.littletonrobotics.junction.LogTable;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

import java.util.Optional;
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
		connect(camera);
		assertEquals(Limelight.CameraType.MOVING, camera.getCameraType());
		double start = Timer.getTimestamp();

		SimHooks.stepTiming(0.02);
		mount.set(new Pose3d(0.2, 0, 0.54, Rotation3d.kZero));
		camera.updateHardwareInputs();

		assertEquals(mount.get(), camera.getRobotRelativeCameraPose());
		double capture = start + 0.01;
		assertEquals(0.52, camera.getRobotRelativeCameraPoseAt(capture).orElseThrow().getZ(), 1e-9);
		assertTrue(camera.getRobotRelativeCameraPoseAt(start - 0.01).isEmpty());
		assertTrue(camera.getRobotRelativeCameraPoseAt(start + 0.03).isEmpty());
		assertArrayEquals(new double[6], publishedPose(camera), 1e-9);
	}

	@Test
	void delayedMegaTagFramesUseTheMountAtExposure() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.2, 0, 0.5, Rotation3d.kZero));
		Limelight camera = new Limelight("limelight-tags", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		connect(camera);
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
		connect(camera);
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
		connect(camera);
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
	void noTagsCannotCreateAPoseFromMountMotion() {
		AtomicReference<Pose3d> mount = new AtomicReference<>(Pose3d.kZero);
		Limelight camera = new Limelight("limelight-empty", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		connect(camera);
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
	void filtersUseTheCorrectedRobotPoseForATiltedMovingCamera() {
		Pose3d robot = new Pose3d(2, 3, 0, new Rotation3d(0, 0, Math.toRadians(25)));
		AtomicReference<Pose3d> mount = new AtomicReference<>(new Pose3d(0.3, 0.15, 0.8, new Rotation3d(0.2, -0.2, 0.7)));
		Limelight camera = new Limelight("limelight-tilt", "Vision", mount::get, LimelightPipeline.APRIL_TAG);
		connect(camera);
		camera.setMT1PoseFilter(LimelightFilters.megaTag1Filter(
			camera, timestamp -> Optional.of(Angle2d.fromDegrees(25)), () -> true, 0.1, Angle2d.fromDegrees(1)
		));

		SimHooks.stepTiming(0.02);
		mount.set(new Pose3d(0.3, 0.15, 0.8, new Rotation3d(0.2, -0.6, 0.7)));
		// The image was captured halfway through the pitch change.
		Pose3d lens = robot.transformBy(new Transform3d(0.3, 0.15, 0.8, new Rotation3d(0.2, -0.4, 0.7)));
		double[] frame = {lens.getX(), lens.getY(), lens.getZ(), Math.toDegrees(lens.getRotation().getX()),
			Math.toDegrees(lens.getRotation().getY()), Math.toDegrees(lens.getRotation().getZ()), 10, 1, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, nowMicros());
		camera.updateMT1();
		assertEquals(robot.toPose2d(), camera.getIndependentRobotPose().orElseThrow().robotPose());
		assertEquals(lens.toPose2d(), camera.getMT1RawData().pose());
	}

	@ParameterizedTest
	@ValueSource(booleans = {true, false})
	void invalidElevatorSampleBreaksHistoryUntilFreshSamplesBracketTheFrame(boolean missing) {
		AtomicReference<Pose3d> position = new AtomicReference<>(Pose3d.kZero);
		Limelight camera = new Limelight("limelight-invalid-mount", "Vision", position::get, LimelightPipeline.APRIL_TAG);
		connect(camera);
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		double[] frame = {2, 3, 0.5, 0, 0, 0, 10, 1, 0, 2, 1};

		SimHooks.stepTiming(0.02);
		position.set(missing ? null : new Pose3d(0, 0, Double.NaN, Rotation3d.kZero));
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		assertTrue(camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp()).isEmpty());
		assertEquals(Pose3d.kZero, camera.getRobotRelativeCameraPose());

		SimHooks.stepTiming(0.02);
		position.set(new Pose3d(0, 0, 0.5, Rotation3d.kZero));
		frame[0] = 2.1;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		assertTrue(camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.01).isEmpty());

		SimHooks.stepTiming(0.02);
		frame[0] = 2.2;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertEquals(2.2, camera.getIndependentRobotPose().orElseThrow().robotPose().getX(), 1e-9);
	}

	@Test
	void invalidRotationAndReportedPoseAreRejectedBeforeFiltering() {
		AtomicReference<Pose3d> position = new AtomicReference<>(new Pose3d(0, 0, 0, new Rotation3d(0, Double.NaN, 0)));
		Limelight camera = new Limelight("limelight-invalid-pose", "Vision", position::get, LimelightPipeline.APRIL_TAG);
		connect(camera);
		assertTrue(camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp()).isEmpty());
		position.set(Pose3d.kZero);
		SimHooks.stepTiming(0.02);
		camera.updateHardwareInputs();
		SimHooks.stepTiming(0.02);
		double[] frame = {Double.POSITIVE_INFINITY, 3, 0, 0, 0, 0, 10, 1, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, nowMicros());
		camera.updateMT1();
		assertEquals(1, camera.getMT1RawData().tagCount());
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@Test
	void newestCompensableFrameReplacesPendingFrameWithoutAnExtraCycle() {
		AtomicReference<Pose3d> position = new AtomicReference<>(Pose3d.kZero);
		Limelight camera = new Limelight("limelight-latest", "Vision", position::get, LimelightPipeline.APRIL_TAG);
		connect(camera);
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		long start = nowMicros();
		entry.set(new double[] {2.002, 3, 0, 0, 0, 0, 8, 1, 0, 2, 1}, start + 10_000);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());

		// Both captures (2 ms and 12 ms) are now bracketed by the mount samples.
		SimHooks.stepTiming(0.02);
		position.set(new Pose3d(0.02, 0, 0, Rotation3d.kZero));
		entry.set(new double[] {3.012, 3, 0, 0, 0, 0, 8, 2, 0, 2, 1}, start + 20_000);
		camera.updateMT1();
		var observation = camera.getIndependentRobotPose().orElseThrow();
		assertEquals(3, observation.robotPose().getX(), 1e-9);
		assertEquals((start + 12_000) / 1e6, observation.timestampSeconds(), 1e-9);
		assertEquals(2, camera.getMT1RawData().tagCount());

		SimHooks.stepTiming(0.02);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@Test
	void invalidNewerPoseDoesNotDisplaceAUsablePendingFrame() {
		Limelight camera = new Limelight("limelight-invalid-newer", "Vision", () -> Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera);
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		entry.set(new double[] {2, 3, 0, 0, 0, 0, 8, 1, 0, 2, 1}, nowMicros() + 10_000);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());

		SimHooks.stepTiming(0.02);
		entry.set(new double[] {Double.NaN, 3, 0, 0, 0, 0, 8, 2, 0, 2, 1}, nowMicros());
		camera.updateMT1();
		assertEquals(2, camera.getIndependentRobotPose().orElseThrow().robotPose().getX(), 1e-9);
		assertEquals(1, camera.getMT1RawData().tagCount());
	}

	@Test
	void pendingFrameIsUsedWhileNewerFrameStillNeedsAnotherMountSample() {
		AtomicReference<Pose3d> position = new AtomicReference<>(Pose3d.kZero);
		Limelight camera = new Limelight("limelight-between", "Vision", position::get, LimelightPipeline.APRIL_TAG);
		connect(camera);
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		long start = nowMicros();
		// The cycle timestamp is frozen while a new frame arrives 10 ms into the cycle.
		entry.set(new double[] {2.002, 3, 0, 0, 0, 0, 8, 1, 0, 2, 1}, start + 10_000);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());

		SimHooks.stepTiming(0.02);
		position.set(new Pose3d(0.02, 0, 0, Rotation3d.kZero));
		entry.set(new double[] {3.022, 3, 0, 0, 0, 0, 8, 2, 0, 2, 1}, start + 30_000);
		camera.updateMT1();
		assertEquals(2, camera.getIndependentRobotPose().orElseThrow().robotPose().getX(), 1e-9);
		assertEquals(1, camera.getMT1RawData().tagCount());

		SimHooks.stepTiming(0.02);
		position.set(new Pose3d(0.04, 0, 0, Rotation3d.kZero));
		camera.updateMT1();
		assertEquals(3, camera.getIndependentRobotPose().orElseThrow().robotPose().getX(), 1e-9);
		assertEquals(2, camera.getMT1RawData().tagCount());
		SimHooks.stepTiming(0.02);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@Test
	void reselectingAprilTagsPreservesCaptureHistory() {
		Limelight camera = new Limelight("limelight-same-pipeline", "Vision", () -> Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera);
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		for (int i = 0; i < 10; i++) {
			SimHooks.stepTiming(0.02);
			camera.setPipeline(LimelightPipeline.APRIL_TAG);
			entry.set(new double[] {2 + i * 0.01, 3, 0, 0, 0, 0, 10, 1, 0, 2, 1}, nowMicros());
			camera.updateMT1();
			assertTrue(camera.getIndependentRobotPose().isPresent());
		}
	}

	@Test
	void negativeLatencyCannotBlockTheNextValidFrame() {
		Limelight camera = new Limelight("limelight-bad-latency", "Vision", () -> Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera);
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		SimHooks.stepTiming(0.02);
		entry.set(new double[] {8, 3, 0, 0, 0, 0, -110, 1, 0, 2, 1}, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		SimHooks.stepTiming(0.02);
		entry.set(new double[] {2, 3, 0, 0, 0, 0, 10, 1, 0, 2, 1}, nowMicros());
		camera.updateMT1();
		assertEquals(2, camera.getIndependentRobotPose().orElseThrow().robotPose().getX(), 1e-9);
	}

	@Test
	void pipelineChangeDiscardsFramesWaitingForMountHistory() {
		Limelight camera = new Limelight("limelight-pending-reset", "Vision", () -> Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera);
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		entry.set(new double[] {2, 3, 0, 0, 0, 0, 8, 1, 0, 2, 1}, nowMicros() + 10_000);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		SimHooks.stepTiming(0.02);
		camera.setPipeline(LimelightPipeline.COLOR_DETECTION);
		camera.setPipeline(LimelightPipeline.APRIL_TAG);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@Test
	void movingCameraRejectsFramesCapturedBeforeTheFirstSample() {
		String name = "limelight-before-connect";
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(name, "botpose_wpiblue");
		double[] frame = {2, 3, 0, 0, 0, 15, 30, 1, 0, 2, 1};
		entry.set(frame, nowMicros() - 80_000);
		Limelight camera = new Limelight(name, "Vision", () -> Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());

		SimHooks.stepTiming(0.02);
		frame[0] = 2.1;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());

		SimHooks.stepTiming(0.02);
		frame[0] = 2.2;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isPresent());
	}

	@Test
	void fixedMountKeepsItsCalibration() {
		Pose3d mount = new Pose3d(0.3, 0.1, 0.5, Rotation3d.kZero);
		Limelight camera = new Limelight("limelight-fixed", "Vision", mount, LimelightPipeline.APRIL_TAG);
		connect(camera);
		camera.updateHardwareInputs();

		assertEquals(Limelight.CameraType.STILL, camera.getCameraType());
		assertEquals(mount, camera.getRobotRelativeCameraPoseAt(-1).orElseThrow());
		assertEquals(mount, camera.getRobotRelativeCameraPose());
		assertArrayEquals(new double[] {0.3, 0.1, 0.5, 0, 0, 0}, publishedPose(camera), 1e-9);

		SimHooks.stepTiming(0.04);
		double[] frame = {2, 3, 0, 0, 0, 15, 20, 1, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, nowMicros());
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
		connect(camera);
		camera.updateMT1();
		camera.updateHardwareInputs();
		assertEquals(1, reads.get());
		assertTrue(camera.getRobotRelativeCameraPoseAt(boot + 0.01).isEmpty());
		assertEquals(1, camera.getRobotRelativeCameraPose().getZ());
		assertArrayEquals(new double[6], publishedPose(camera), 1e-9);
	}

	@Test
	void fixedCameraRetainsMT1AcrossHardwareAndMT2Updates() {
		Limelight camera = new Limelight("limelight-streams", "Vision", Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera);
		camera.setRobotOrientation(new Rotation3d(0, 0, Math.PI / 4));
		assertArrayEquals(new double[] {45, 0, 0, 0, 0, 0},
			LimelightHelpers.getLimelightNTDoubleArray(camera.getName(), "robot_orientation_set"), 1e-9);
		double[] frame = {2, 3, 0, 0, 0, 45, 10, 1, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, nowMicros());
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_orb_wpiblue").set(frame, nowMicros());
		camera.updateMT1();
		var first = camera.getIndependentRobotPose().orElseThrow();

		SimHooks.stepTiming(0.02);
		camera.updateHardwareInputs();
		camera.updateMT2();
		assertEquals(first, camera.getIndependentRobotPose().orElseThrow());
		assertTrue(camera.getOrientationRequiringRobotPose().isPresent());
	}

	@Test
	void movingCameraRestartsHistoryAndCalibrationOnReconnect() {
		Limelight camera = new Limelight("limelight-reboot", "Vision", () -> new Pose3d(0.2, 0, 0, Rotation3d.kZero), LimelightPipeline.APRIL_TAG);
		connect(camera);
		LimelightHelpers.getLimelightNTTableEntry(camera.getName(), "getpipe").unpublish();
		SimHooks.stepTiming(0.02);
		double[] frame = {2, 3, 0, 0, 0, 10, 10, 1, 0, 2, 1};
		var entry = LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue");
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());

		LimelightHelpers.setCameraPose_RobotSpace(camera.getName(), 1, 2, 3, 0, 0, 0);
		SimHooks.stepTiming(0.02);
		connect(camera);
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		assertArrayEquals(new double[6], publishedPose(camera), 1e-9);
		assertTrue(camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.01).isEmpty());

		SimHooks.stepTiming(0.02);
		frame[0] += 0.01;
		entry.set(frame, nowMicros());
		camera.updateMT1();
		assertTrue(camera.getIndependentRobotPose().isPresent());
	}

	@Test
	void replayRetainsRaw3DPoseAndCaptureTime() {
		double[] frame = {2, 3, 0.7, 12, -15, 22, 20, 1, 0, 2, 1, 4, 0, 0, 0, 2, 3, 0.1};
		MovingMT1InputsAutoLogged live = new MovingMT1InputsAutoLogged();
		LimelightHelpers.getLimelightDoubleArrayEntry("limelight-replay", "botpose_wpiblue").set(frame, 1_040_000);
		live.read("limelight-replay");
		LogTable table = new LogTable(1_050_000);
		live.toLog(table);
		MovingMT1InputsAutoLogged replay = new MovingMT1InputsAutoLogged();
		replay.fromLog(table);
		assertEquals(1_040_000, replay.publishTimestampMicros);
		assertEquals(1, replay.getEstimate().tagCount());
		assertEquals(4, replay.getEstimate().rawFiducials()[0].id());
		assertEquals(0.7, replay.getRawPose().getZ());
		assertEquals(Math.toRadians(12), replay.getRawPose().getRotation().getX(), 1e-9);
		assertEquals(Math.toRadians(-15), replay.getRawPose().getRotation().getY(), 1e-9);
		assertEquals(1.02, replay.getEstimate().timestampSeconds(), 1e-9);
		assertEquals(live.getRawPose(), replay.getRawPose());
	}

	@Test
	void frameBeforeFirstSampleKeepsRawTagCount() {
		Limelight camera = new Limelight("limelight-early", "Vision", () -> Pose3d.kZero, LimelightPipeline.APRIL_TAG);
		connect(camera);
		double[] frame = {2, 3, 0.25, 10, 0, 5, 30, 3, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_wpiblue").set(frame, nowMicros());
		camera.updateMT1();
		assertEquals(3, camera.getMT1RawData().tagCount());
		assertTrue(camera.getIndependentRobotPose().isEmpty());
	}

	@ParameterizedTest
	@ValueSource(doubles = {0, 45, 90, 110, 180})
	void movingCameraNeverUsesMT2EvenForYawOnlyOrInvertedMounts(double pitchDegrees) {
		Pose3d pose = new Pose3d(0, 0.15, 0.6, new Rotation3d(0, Math.toRadians(pitchDegrees), 0.3));
		Limelight camera = new Limelight("limelight-pitch-" + (int) pitchDegrees, "Vision", () -> pose, LimelightPipeline.APRIL_TAG);
		connect(camera);
		SimHooks.stepTiming(0.04);
		double[] frame = {2, 3, 0, 0, 0, 30, 20, 1, 0, 2, 1};
		LimelightHelpers.getLimelightDoubleArrayEntry(camera.getName(), "botpose_orb_wpiblue").set(frame, nowMicros());
		camera.updateHardwareInputs();
		camera.setRobotOrientation(Rotation3d.kZero);
		camera.updateMT2();
		assertTrue(camera.getOrientationRequiringRobotPose().isEmpty());
		assertEquals(0, LimelightHelpers.getLimelightNTDoubleArray(camera.getName(), "robot_orientation_set").length);
		assertEquals(pose, camera.getRobotRelativeCameraPoseAt(Timer.getTimestamp() - 0.02).orElseThrow());
	}

	private static long nowMicros() {
		return Math.round(Timer.getTimestamp() * 1e6);
	}

	private static void connect(Limelight camera) {
		LimelightHelpers.setLimelightNTDouble(camera.getName(), "getpipe", LimelightPipeline.APRIL_TAG.getPipelineIndex());
		camera.updateHardwareInputs();
	}

	private static double[] publishedPose(Limelight camera) {
		return LimelightHelpers.getLimelightNTDoubleArray(camera.getName(), "camerapose_robotspace_set");
	}

}
