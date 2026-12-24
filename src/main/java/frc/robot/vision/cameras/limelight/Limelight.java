package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.RobotPoseObservation;
import frc.robot.vision.cameras.CameraMount;
import frc.robot.vision.cameras.limelight.inputs.LimelightInputsSet;
import frc.robot.vision.cameras.limelight.inputs.MTInputsAutoLogged;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.interfaces.OrientationRequiringRobotPoseSupplier;
import frc.robot.vision.interfaces.IndependentRobotPoseSupplier;
import frc.utils.Conversions;
import frc.utils.angle2d.Angle2d;
import frc.utils.limelight.LimelightHelpers;
import frc.utils.Filter;
import frc.utils.limelight.LimelightHelpersAdditions;
import frc.utils.math.StandardDeviations2D;
import org.littletonrobotics.junction.Logger;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Function;
import java.util.function.Supplier;

public class Limelight implements ObjectDetector, IndependentRobotPoseSupplier, OrientationRequiringRobotPoseSupplier {

	public enum CameraType {
		MOVING,
		STILL
	}

	private final String name;
	private final String logPath;
	private final LimelightMount mount;

	private final ArrayList<DetectedObjectObservation> neuralDetections;
	private final ArrayList<DetectedObjectObservation> colorDetections;

	private final LimelightInputsSet inputs;

	private final MegaTagStream mt1 = new MegaTagStream(false);
	private final MegaTagStream mt2 = new MegaTagStream(true);
	private final FrameTracker targets = new FrameTracker();
	private long hardwareCycleMicros = -1;
	private long validFromMicros;
	private double maxMountMetersPerSecond = Double.POSITIVE_INFINITY;
	private double maxMountRadiansPerSecond = Double.POSITIVE_INFINITY;

	private Function<LimelightHelpers.RawDetection, Boolean> neuralDetectionFilter;
	private Function<LimelightHelpers.RawTarget, Boolean> colorDetectionFilter;
	private Filter mt1PoseFilter;
	private Filter mt2PoseFilter;

	private Supplier<StandardDeviations2D> calculateMT1StdDevs;
	private Supplier<StandardDeviations2D> calculateMT2StdDevs;

	private LimelightPipeline pipeline;

	public Limelight(String name, String logPathPrefix, Pose3d robotRelativeCameraPose, LimelightPipeline pipeline) {
		this(name, logPathPrefix, CameraMount.fixed(robotRelativeCameraPose), pipeline);
	}

	/**
	 * Supply the measured WPILib camera pose after subsystem refresh. The reference is identity. For a tilted reference, use
	 * {@link CameraMount#moving(Pose3d, Supplier)}.
	 */
	public Limelight(String name, String logPathPrefix, Supplier<Pose3d> robotRelativeCameraPoseSupplier, LimelightPipeline pipeline) {
		this(name, logPathPrefix, CameraMount.moving(robotRelativeCameraPoseSupplier), pipeline);
	}

	/** A composed mount uses WPILib coordinates. Limelight calibration conversion happens at the camera boundary. */
	public Limelight(String name, String logPathPrefix, CameraMount mount, LimelightPipeline pipeline) {
		this.name = name;
		this.logPath = logPathPrefix + "/" + name;
		this.mount = new LimelightMount(mount);
		configureReferenceMount();

		this.neuralDetections = new ArrayList<>();
		this.colorDetections = new ArrayList<>();

		this.inputs = new LimelightInputsSet();

		this.neuralDetectionFilter = rawDetection -> true;
		this.colorDetectionFilter = rawTarget -> true;
		this.mt1PoseFilter = Filter.nonFilteringFilter();
		this.mt2PoseFilter = Filter.nonFilteringFilter();

		this.calculateMT1StdDevs = () -> LimelightStdDevCalculations.DEFAULT_STD_DEVS;
		this.calculateMT2StdDevs = () -> LimelightStdDevCalculations.DEFAULT_STD_DEVS;

		setPipeline(pipeline);
	}

	public void updateNeuralDetection() {
		if (!pipeline.isNeuralDetecting()) {
			return;
		}
		ensureHardwareInputs();
		neuralDetections.clear();
		var data = inputs.neuralDetectionInputs();
		TimestampedDoubleArray frame = LimelightHelpers.getLimelightDoubleArrayEntry(name, "t2d").getAtomic();
		data.target2dValues = LimelightTarget2dValues.fromArray(frame.value);
		data.publishTimestampMicros = frame.timestamp;
		data.rawDetections = LimelightHelpers.getRawDetections(name);
		Logger.processInputs(logPath + "/neuralDetectionInputs", data);

		double timestamp = data.target2dValues.getCaptureTimestampSeconds(data.publishTimestampMicros);
		getDetectionPose(data.publishTimestampMicros, timestamp).ifPresent(pose -> {
			for (var detection : getRawDetections()) {
				if (neuralDetectionFilter.apply(detection)) {
					addDetection(neuralDetections, pose, detection.classId(), detection.txnc(), detection.tync(), timestamp);
				}
			}
		});
		Logger.recordOutput(logPath + "/neuralDetections", neuralDetections.toArray(new DetectedObjectObservation[0]));
	}

	public void updateColorDetection() {
		if (!pipeline.isColorDetecting()) {
			return;
		}
		ensureHardwareInputs();
		colorDetections.clear();
		var data = inputs.colorDetectionInputs();
		TimestampedDoubleArray frame = LimelightHelpers.getLimelightDoubleArrayEntry(name, "t2d").getAtomic();
		data.target2dValues = LimelightTarget2dValues.fromArray(frame.value);
		data.publishTimestampMicros = frame.timestamp;
		data.rawTargets = LimelightHelpers.getRawTargets(name);
		Logger.processInputs(logPath + "/colorDetectionInputs", data);

		double timestamp = data.target2dValues.getCaptureTimestampSeconds(data.publishTimestampMicros);
		getDetectionPose(data.publishTimestampMicros, timestamp).ifPresent(pose -> {
			for (var target : getRawTargets()) {
				if (colorDetectionFilter.apply(target)) {
					addDetection(colorDetections, pose, 0, target.txnc(), target.tync(), timestamp);
				}
			}
		});
		Logger.recordOutput(logPath + "/colorDetections", colorDetections.toArray(new DetectedObjectObservation[0]));
	}

	private Optional<Pose3d> getDetectionPose(long publishMicros, double timestamp) {
		if (!targets.accept(publishMicros, timestamp) || !getTarget2dValues().isValid()) {
			return Optional.empty();
		}
		return getCapturePose(timestamp, logPath + "/t2d");
	}

	private void addDetection(List<DetectedObjectObservation> output, Pose3d pose, int id, double tx, double ty, double timestamp) {
		pipeline.getDetectedObjectType(id)
			.flatMap(
				type -> ObjectDetectionMath.getDetectedObjectObservation(pose, type, Angle2d.fromDegrees(tx), Angle2d.fromDegrees(ty), timestamp)
			)
			.ifPresent(output::add);
	}

	public void updateMT1() {
		if (pipeline.isUsingMT()) {
			ensureHardwareInputs();
			mt1.update(inputs.mt1Inputs(), calculateMT1StdDevs);
		}
	}

	/** MT2 depends on synchronized external heading. Use MT1 for every moving mount, including yaw-only turrets. */
	public void updateMT2() {
		if (pipeline.isUsingMT() && mount.getType() == CameraType.STILL) {
			ensureHardwareInputs();
			mt2.update(inputs.mt2Inputs(), calculateMT2StdDevs);
		}
	}

	private void ensureHardwareInputs() {
		if (hardwareCycleMicros != Logger.getTimestamp()) {
			updateHardwareInputs();
		}
	}

	/** Call after refreshing mechanism sensors. AdvantageKit provides the same cycle timestamp during replay. */
	public void updateHardwareInputs() {
		long cycle = Logger.getTimestamp();
		var hardware = inputs.hardwareInputs();
		boolean wasConnected = hardware.connected;
		hardware.connected = LimelightHelpersAdditions.getIsConnected(name);
		hardware.pipelineIndex = (int) LimelightHelpers.getCurrentPipelineIndex(name);
		hardware.temperatureCelsius = LimelightHelpersAdditions.getTemperatureCelsius(name);
		Logger.processInputs(logPath, hardware);
		if (hardware.connected && !wasConnected) {
			configureReferenceMount();
			if (hardwareCycleMicros >= 0) {
				resetStreams(cycle);
			}
		}
		hardwareCycleMicros = cycle;
		clearObservations();
		mount.update(Conversions.microSecondsToSeconds(cycle));
		Logger.recordOutput(logPath + "/robotRelativeCameraPose", mount.getCurrentPose());
	}

	private void clearObservations() {
		mt1.clear();
		mt2.clear();
		colorDetections.clear();
		neuralDetections.clear();
	}

	private void resetStreams(long timestampMicros) {
		validFromMicros = timestampMicros;
		mt1.frames.reset();
		mt2.frames.reset();
		targets.reset();
		clearObservations();
	}

	/** Optional capture-time rejection thresholds for motion blur or flex. Defaults are unbounded. */
	public void setMountSpeedLimits(double metersPerSecond, double radiansPerSecond) {
		if (!(metersPerSecond >= 0 && radiansPerSecond >= 0)) {
			throw new IllegalArgumentException("Mount speed limits must be nonnegative");
		}
		maxMountMetersPerSecond = metersPerSecond;
		maxMountRadiansPerSecond = radiansPerSecond;
	}

	private Optional<Pose3d> getCapturePose(double timestamp, String path) {
		Optional<Pose3d> pose = mount.getPoseAt(timestamp);
		Logger.recordOutput(path + "/outsideMountHistory", pose.isEmpty());
		boolean tooFast = pose.isPresent() && mount.exceedsSpeedLimits(timestamp, maxMountMetersPerSecond, maxMountRadiansPerSecond);
		Logger.recordOutput(path + "/excessiveMountSpeed", tooFast);
		return tooFast ? Optional.empty() : pose;
	}

	public String getName() {
		return name;
	}

	public CameraType getCameraType() {
		return mount.getType();
	}

	/** Latest WPILib sample (forward, left, up), or the nominal reference before the first refresh. */
	public Pose3d getRobotRelativeCameraPose() {
		return mount.getCurrentPose();
	}

	/** Returns the calibration at the given robot timestamp, or empty outside a moving mount's recorded history. */
	public Optional<Pose3d> getRobotRelativeCameraPoseAt(double timestampSeconds) {
		return mount.getPoseAt(timestampSeconds);
	}

	@Override
	public List<DetectedObjectObservation> getRobotRelativeObjectTranslations() {
		if (pipeline.isNeuralDetecting()) {
			return getRobotRelativeNeuralDetections();
		} else if (pipeline.isColorDetecting()) {
			return getRobotRelativeColorDetections();
		}
		return new ArrayList<>();
	}

	@Override
	public Optional<RobotPoseObservation> getIndependentRobotPose() {
		return mt1.filtered(mt1PoseFilter);
	}

	@Override
	public Optional<RobotPoseObservation> getOrientationRequiringRobotPose() {
		return mt2.filtered(mt2PoseFilter);
	}

	public Optional<Pose3d> getMT1RobotPose3d() {
		return mt1.pose;
	}

	public Optional<Pose3d> getMT2RobotPose3d() {
		return mt2.pose;
	}

	public List<DetectedObjectObservation> getRobotRelativeNeuralDetections() {
		if (pipeline.isNeuralDetecting()) {
			return new ArrayList<>(neuralDetections);
		}
		return new ArrayList<>();
	}

	public List<DetectedObjectObservation> getRobotRelativeColorDetections() {
		if (pipeline.isColorDetecting()) {
			return new ArrayList<>(colorDetections);
		}
		return new ArrayList<>();
	}

	public Function<LimelightHelpers.RawDetection, Boolean> getNeuralDetectionFilter() {
		return neuralDetectionFilter;
	}

	public Function<LimelightHelpers.RawTarget, Boolean> getColorDetectionFilter() {
		return colorDetectionFilter;
	}

	public Filter getMt1PoseFilter() {
		return mt1PoseFilter;
	}

	public Filter getMt2PoseFilter() {
		return mt2PoseFilter;
	}

	@Override
	public void setRobotOrientation(Rotation3d robotOrientation) {
		setRobotOrientation(robotOrientation, 0);
	}

	/** Fixed-camera MT2 only. The chassis yaw rate is in degrees per second. The configured Limelight IMU mode is preserved. */
	public void setRobotOrientation(Rotation3d robotOrientation, double yawRateDegreesPerSecond) {
		if (mount.getType() == CameraType.MOVING) {
			return;
		}
		LimelightHelpers.SetRobotOrientation(
			name,
			Math.toDegrees(robotOrientation.getZ()),
			yawRateDegreesPerSecond,
			Math.toDegrees(robotOrientation.getY()),
			0,
			Math.toDegrees(robotOrientation.getX()),
			0
		);
	}

	public void setPipeline(LimelightPipeline pipeline) {
		if (this.pipeline != null) {
			resetStreams(Logger.getTimestamp());
		}
		this.pipeline = pipeline;
		LimelightHelpers.setPipelineIndex(name, pipeline.getPipelineIndex());
	}

	public void setNeuralDetectionFilter(Function<LimelightHelpers.RawDetection, Boolean> neuralDetectionFilter) {
		this.neuralDetectionFilter = neuralDetectionFilter;
	}

	public void setColorDetectionFilter(Function<LimelightHelpers.RawTarget, Boolean> colorDetectionFilter) {
		this.colorDetectionFilter = colorDetectionFilter;
	}

	public void setMT1PoseFilter(Filter mt1RobotPoseFilter) {
		this.mt1PoseFilter = mt1RobotPoseFilter;
	}

	public void setMT2PoseFilter(Filter mt2RobotPoseFilter) {
		this.mt2PoseFilter = mt2RobotPoseFilter;
	}

	public void setMT1StdDevsCalculation(Supplier<StandardDeviations2D> calculateMT1StdDevs) {
		this.calculateMT1StdDevs = calculateMT1StdDevs;
	}

	public void setMT2StdDevsCalculation(Supplier<StandardDeviations2D> calculateMT2StdDevs) {
		this.calculateMT2StdDevs = calculateMT2StdDevs;
	}

	protected LimelightTarget2dValues getTarget2dValues() {
		if (pipeline.isNeuralDetecting()) {
			return inputs.neuralDetectionInputs().target2dValues;
		} else if (pipeline.isColorDetecting()) {
			return inputs.colorDetectionInputs().target2dValues;
		}
		return new LimelightTarget2dValues();
	}

	protected LimelightHelpers.RawDetection[] getRawDetections() {
		return inputs.neuralDetectionInputs().rawDetections;
	}

	protected LimelightHelpers.RawTarget[] getRawTargets() {
		return inputs.colorDetectionInputs().rawTargets;
	}

	protected LimelightHelpers.PoseEstimate getMT1RawData() {
		return mt1.raw;
	}

	protected LimelightHelpers.PoseEstimate getMT2RawData() {
		return mt2.raw;
	}

	private void configureReferenceMount() {
		Pose3d reference = mount.getReferencePose();
		// The Limelight configuration uses right-positive Y and upward-positive pitch.
		LimelightHelpers.setCameraPose_RobotSpace(
			name,
			reference.getX(),
			-reference.getY(),
			reference.getZ(),
			Math.toDegrees(reference.getRotation().getX()),
			-Math.toDegrees(reference.getRotation().getY()),
			Math.toDegrees(reference.getRotation().getZ())
		);
	}

	private final class FrameTracker {

		private long lastProcessedTimestampMicros;
		private double lastCaptureSeconds = Double.NEGATIVE_INFINITY;

		void reset() {
			lastProcessedTimestampMicros = validFromMicros;
			lastCaptureSeconds = Double.NEGATIVE_INFINITY;
		}

		boolean accept(long publishMicros, double captureSeconds) {
			if (publishMicros <= lastProcessedTimestampMicros) {
				return false;
			}
			lastProcessedTimestampMicros = publishMicros;
			if (!inputs.hardwareInputs().connected || inputs.hardwareInputs().pipelineIndex != pipeline.getPipelineIndex()) {
				return false;
			}
			if (
				!Double.isFinite(captureSeconds)
					|| captureSeconds <= lastCaptureSeconds
					|| (validFromMicros > 0 && captureSeconds < Conversions.microSecondsToSeconds(validFromMicros))
			) {
				return false;
			}
			lastCaptureSeconds = captureSeconds;
			return true;
		}

	}

	private final class MegaTagStream {

		private final boolean isMT2;
		private final FrameTracker frames = new FrameTracker();
		private LimelightHelpers.PoseEstimate raw = new LimelightHelpers.PoseEstimate();
		private Optional<Pose3d> pose = Optional.empty();
		private Optional<RobotPoseObservation> observation = Optional.empty();

		MegaTagStream(boolean isMT2) {
			this.isMT2 = isMT2;
		}

		void clear() {
			pose = Optional.empty();
			observation = Optional.empty();
		}

		void update(MTInputsAutoLogged data, Supplier<StandardDeviations2D> deviations) {
			clear();
			String path = logPath + (isMT2 ? "/mt2" : "/mt1");
			String entry = isMT2 ? "botpose_orb_wpiblue" : "botpose_wpiblue";
			data.read(LimelightHelpers.getLimelightDoubleArrayEntry(name, entry).getAtomic(), mount.getReferencePose());
			Logger.processInputs(path + "Inputs", data);
			raw = data.getEstimate(isMT2);
			if (!frames.accept(data.publishTimestampMicros, raw.timestampSeconds()) || raw.tagCount() <= 0) {
				return;
			}
			Optional<Pose3d> capture = getCapturePose(raw.timestampSeconds(), path);
			if (capture.isEmpty()) {
				return;
			}
			Pose3d compensated = LimelightMount.compensate(data.rawPose, data.referencePose, capture.get());
			pose = Optional.of(compensated);
			Logger.recordOutput(path + "/compensatedPose", compensated);
			RobotPoseObservation result = new RobotPoseObservation(raw.timestampSeconds(), compensated.toPose2d(), deviations.get(), name);
			observation = Optional.of(result);
			Logger.recordOutput(path + "/poseObservation", result);
		}

		Optional<RobotPoseObservation> filtered(Filter filter) {
			boolean passed = observation.isPresent() && filter.passesFilter();
			Logger.recordOutput(logPath + (isMT2 ? "/mt2/passesFilter" : "/mt1/passesFilter"), passed);
			return passed ? observation : Optional.empty();
		}

	}

}
