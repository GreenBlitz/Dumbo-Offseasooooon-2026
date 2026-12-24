package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.RobotPoseObservation;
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
import frc.utils.time.TimeUtil;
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
	private final CameraType cameraType;
	private final Supplier<Pose3d> cameraPoseSupplier;
	private final TimeInterpolatableBuffer<Pose3d> poseHistory = TimeInterpolatableBuffer.createBuffer(2.0);
	private Pose3d robotRelativeCameraPose;
	private long hardwareCycleMicros = -1;
	private long validFromMicros;
	private final FrameTracker mt1 = new FrameTracker(false);
	private final FrameTracker mt2 = new FrameTracker(true);
	private MTInputsAutoLogged pendingMT1;

	private final ArrayList<DetectedObjectObservation> neuralDetections;
	private final ArrayList<DetectedObjectObservation> colorDetections;

	private final LimelightInputsSet inputs;

	private Optional<RobotPoseObservation> mt1PoseObservation = Optional.empty();
	private Optional<RobotPoseObservation> mt2PoseObservation = Optional.empty();

	private Function<LimelightHelpers.RawDetection, Boolean> neuralDetectionFilter;
	private Function<LimelightHelpers.RawTarget, Boolean> colorDetectionFilter;
	private Filter mt1PoseFilter;
	private Filter mt2PoseFilter;

	private Supplier<StandardDeviations2D> calculateMT1StdDevs;
	private Supplier<StandardDeviations2D> calculateMT2StdDevs;

	private LimelightPipeline pipeline;

	/** Fixed cameras keep the existing Limelight calibration convention (right-positive Y, upward-positive pitch). */
	public Limelight(String name, String logPathPrefix, Pose3d robotRelativeCameraPose, LimelightPipeline pipeline) {
		this(name, logPathPrefix, () -> robotRelativeCameraPose, CameraType.STILL, pipeline);
	}

	/** Supply the measured robot-to-camera pose in WPILib coordinates (forward, left, up). Sampled after subsystem refresh. */
	public Limelight(String name, String logPathPrefix, Supplier<Pose3d> cameraPoseSupplier, LimelightPipeline pipeline) {
		this(name, logPathPrefix, cameraPoseSupplier, CameraType.MOVING, pipeline);
	}

	private Limelight(
		String name,
		String logPathPrefix,
		Supplier<Pose3d> cameraPoseSupplier,
		CameraType cameraType,
		LimelightPipeline pipeline
	) {
		this.name = name;
		this.logPath = logPathPrefix + "/" + name;

		this.cameraType = cameraType;
		this.cameraPoseSupplier = cameraPoseSupplier;
		// With identity calibration MT1 reports the field pose of the lens. Only the robot applies the moving offset.
		this.robotRelativeCameraPose = cameraType == CameraType.STILL ? cameraPoseSupplier.get() : Pose3d.kZero;
		configureCameraPose();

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
		if (pipeline.isNeuralDetecting()) {
			neuralDetections.clear();

			inputs.neuralDetectionInputs().target2dValues = LimelightTarget2dValues.fromArray(LimelightHelpers.getT2DArray(name));
			inputs.neuralDetectionInputs().rawDetections = LimelightHelpers.getRawDetections(name);
			Logger.processInputs(logPath + "/neuralDetectionInputs", inputs.neuralDetectionInputs());

			if (getTarget2dValues().isValid()) {
				for (LimelightHelpers.RawDetection rawDetection : getRawDetections()) {
					if (neuralDetectionFilter.apply(rawDetection)) {
						pipeline.getDetectedObjectType(rawDetection.classId()).ifPresent(objectType -> {
							DetectedObjectObservation observation = ObjectDetectionMath.getDetectedObjectObservation(
								robotRelativeCameraPose,
								objectType,
								Angle2d.fromDegrees(rawDetection.txnc()),
								Angle2d.fromDegrees(rawDetection.tync()),
								getTarget2dTimestampSeconds(getTarget2dValues())
							);

							if (doesObservationExist(observation)) {
								neuralDetections.add(observation);
							}
						});
					}
				}
			}
			Logger.recordOutput(logPath + "/neuralDetections", neuralDetections.toArray(new DetectedObjectObservation[0]));
		}
	}

	public void updateColorDetection() {
		if (pipeline.isColorDetecting()) {
			colorDetections.clear();

			inputs.colorDetectionInputs().target2dValues = LimelightTarget2dValues.fromArray(LimelightHelpers.getT2DArray(name));
			inputs.colorDetectionInputs().rawTargets = LimelightHelpers.getRawTargets(name);
			Logger.processInputs(logPath + "/colorDetectionInputs", inputs.colorDetectionInputs());

			if (getTarget2dValues().isValid()) {
				for (LimelightHelpers.RawTarget rawTarget : getRawTargets()) {
					if (colorDetectionFilter.apply(rawTarget)) {
						pipeline.getDetectedObjectType(0).ifPresent(objectType -> {
							DetectedObjectObservation observation = ObjectDetectionMath.getDetectedObjectObservation(
								robotRelativeCameraPose,
								objectType,
								Angle2d.fromDegrees(rawTarget.txnc()),
								Angle2d.fromDegrees(rawTarget.tync()),
								getTarget2dTimestampSeconds(getTarget2dValues())
							);

							if (doesObservationExist(observation)) {
								colorDetections.add(observation);
							}
						});
					}
				}
			}
			Logger.recordOutput(logPath + "/colorDetections", colorDetections.toArray(new DetectedObjectObservation[0]));
		}
	}

	public void updateMT1() {
		if (!pipeline.isUsingMT()) {
			return;
		}
		ensureHardwareInputs();
		mt1PoseObservation = Optional.empty();
		if (!readMT1Frame()) {
			return;
		}

		double captureTime = mt1.raw.timestampSeconds();
		Pose3d robotPose = mt1.frame.getRawPose();
		if (cameraType == CameraType.MOVING) {
			var cameraPose = getRobotRelativeCameraPoseAt(captureTime);
			if (cameraPose.isEmpty()) {
				return;
			}
			// field-to-robot = field-to-camera * inverse(robot-to-camera at exposure).
			robotPose = robotPose.transformBy(new Transform3d(cameraPose.get(), Pose3d.kZero));
		}
		if (!isFinite(robotPose)) {
			return;
		}
		var observation = new RobotPoseObservation(captureTime, robotPose.toPose2d(), calculateMT1StdDevs.get(), name);
		mt1PoseObservation = Optional.of(observation);
		Logger.recordOutput(logPath + "/mt1/poseObservation", observation);
	}

	private boolean readMT1Frame() {
		var data = inputs.mt1Inputs();
		double now = Conversions.microSecondsToSeconds(hardwareCycleMicros);
		boolean pendingReady = pendingMT1 != null && mt1.lastCaptureSeconds <= now;
		boolean fresh = mt1.read(data);
		if (!isPipelineReady()) {
			pendingMT1 = null;
			return false;
		}

		// An exposure can be newer than this cycle's pose sample. Retain its data even if NT publishes again before the next cycle.
		if (pendingReady) {
			mt1.use(pendingMT1);
			pendingMT1 = fresh ? data.clone() : null;
			return true;
		}
		if (fresh && cameraType == CameraType.MOVING && mt1.raw.timestampSeconds() > now) {
			pendingMT1 = data.clone();
			return false;
		}
		return fresh;
	}

	public void updateMT2() {
		if (cameraType == CameraType.MOVING || !pipeline.isUsingMT()) {
			return;
		}
		ensureHardwareInputs();
		mt2PoseObservation = Optional.empty();
		if (!mt2.read(inputs.mt2Inputs())) {
			return;
		}
		var observation = new RobotPoseObservation(mt2.raw.timestampSeconds(), mt2.raw.pose(), calculateMT2StdDevs.get(), name);
		mt2PoseObservation = Optional.of(observation);
		Logger.recordOutput(logPath + "/mt2/poseObservation", observation);
	}

	private void ensureHardwareInputs() {
		if (hardwareCycleMicros != Logger.getTimestamp()) {
			updateHardwareInputs();
		}
	}

	private boolean isPipelineReady() {
		return inputs.hardwareInputs().connected && inputs.hardwareInputs().pipelineIndex == pipeline.getPipelineIndex();
	}

	public void updateHardwareInputs() {
		long cycle = Logger.getTimestamp();
		var hardware = inputs.hardwareInputs();
		boolean wasConnected = hardware.connected;
		hardware.connected = LimelightHelpersAdditions.getIsConnected(name);
		hardware.temperatureCelsius = LimelightHelpersAdditions.getTemperatureCelsius(name);
		hardware.pipelineIndex = (int) LimelightHelpers.getCurrentPipelineIndex(name);
		Logger.processInputs(logPath, hardware);
		if (hardware.connected && !wasConnected) {
			configureCameraPose();
			resetFrames(cycle);
		}
		if (hardwareCycleMicros == cycle) {
			return;
		}
		hardwareCycleMicros = cycle;
		mt1PoseObservation = Optional.empty();
		mt2PoseObservation = Optional.empty();
		if (cameraType == CameraType.MOVING) {
			Pose3d sample = cameraPoseSupplier.get();
			if (!isFinite(sample)) {
				// Never interpolate through a bad encoder reading.
				poseHistory.clear();
				return;
			}
			robotRelativeCameraPose = sample;
			poseHistory.addSample(Conversions.microSecondsToSeconds(cycle), sample);
			Logger.recordOutput(logPath + "/robotRelativeCameraPose", sample);
		}
	}

	private static boolean isFinite(Pose3d pose) {
		var q = pose.getRotation().getQuaternion();
		return Double.isFinite(pose.getX())
			&& Double.isFinite(pose.getY())
			&& Double.isFinite(pose.getZ())
			&& Double.isFinite(q.getW())
			&& Double.isFinite(q.getX())
			&& Double.isFinite(q.getY())
			&& Double.isFinite(q.getZ());
	}

	public CameraType getCameraType() {
		return cameraType;
	}

	/** WPILib clamps samples outside the buffer. Reject them instead of substituting the wrong camera position. */
	public Optional<Pose3d> getRobotRelativeCameraPoseAt(double timestampSeconds) {
		if (!Double.isFinite(timestampSeconds)) {
			return Optional.empty();
		}
		if (cameraType == CameraType.STILL) {
			return Optional.of(robotRelativeCameraPose);
		}
		var samples = poseHistory.getInternalBuffer();
		if (samples.isEmpty() || timestampSeconds < samples.firstKey() || timestampSeconds > samples.lastKey()) {
			return Optional.empty();
		}
		return poseHistory.getSample(timestampSeconds);
	}

	public String getName() {
		return name;
	}

	public Pose3d getRobotRelativeCameraPose() {
		return robotRelativeCameraPose;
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
		var filtered = mt1PoseObservation.filter(observation -> mt1PoseFilter.passesFilter());
		Logger.recordOutput(logPath + "/mt1/passesFilter", filtered.isPresent());
		return filtered;
	}

	Pose2d getMT1RobotPose() {
		return mt1PoseObservation.map(RobotPoseObservation::robotPose).orElse(Pose2d.kZero);
	}

	@Override
	public Optional<RobotPoseObservation> getOrientationRequiringRobotPose() {
		var filtered = mt2PoseObservation.filter(observation -> mt2PoseFilter.passesFilter());
		Logger.recordOutput(logPath + "/mt2/passesFilter", filtered.isPresent());
		return filtered;
	}

	public List<DetectedObjectObservation> getRobotRelativeNeuralDetections() {
		if (pipeline.isNeuralDetecting()) {
			return (ArrayList<DetectedObjectObservation>) neuralDetections.clone();
		}
		return new ArrayList<>();
	}

	public List<DetectedObjectObservation> getRobotRelativeColorDetections() {
		if (pipeline.isColorDetecting()) {
			return (ArrayList<DetectedObjectObservation>) colorDetections.clone();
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
		if (cameraType == CameraType.MOVING) {
			return;
		}
		LimelightHelpers.SetRobotOrientation(
			name,
			Math.toDegrees(robotOrientation.getZ()),
			0,
			Math.toDegrees(robotOrientation.getY()),
			0,
			Math.toDegrees(robotOrientation.getX()),
			0
		);
	}

	public void setPipeline(LimelightPipeline pipeline) {
		resetFrames(Logger.getTimestamp());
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

	protected Pose3d getMT1PrimaryTagPoseInCameraSpace() {
		return mt1.frame.primaryTagPoseInCameraSpace;
	}

	protected Pose3d getMT2PrimaryTagPoseInCameraSpace() {
		return mt2.frame.primaryTagPoseInCameraSpace;
	}

	protected LimelightHelpers.PoseEstimate getMT1RawData() {
		return mt1.raw;
	}

	protected LimelightHelpers.PoseEstimate getMT2RawData() {
		return mt2.raw;
	}

	private void resetFrames(long timestampMicros) {
		validFromMicros = timestampMicros;
		mt1.reset();
		mt2.reset();
		pendingMT1 = null;
		mt1PoseObservation = Optional.empty();
		mt2PoseObservation = Optional.empty();
	}

	private final class FrameTracker {

		private final boolean isMT2;
		private MTInputsAutoLogged frame = new MTInputsAutoLogged();
		private LimelightHelpers.PoseEstimate raw = new LimelightHelpers.PoseEstimate();
		private long lastPublishMicros;
		private double lastCaptureSeconds;

		FrameTracker(boolean isMT2) {
			this.isMT2 = isMT2;
		}

		void use(MTInputsAutoLogged data) {
			frame = data;
			raw = data.getEstimate(isMT2);
		}

		void reset() {
			lastPublishMicros = validFromMicros;
			lastCaptureSeconds = Double.NEGATIVE_INFINITY;
		}

		boolean read(MTInputsAutoLogged data) {
			data.read(name, isMT2);
			Logger.processInputs(logPath + (isMT2 ? "/mt2Inputs" : "/mt1Inputs"), data);
			use(data);
			if (data.publishTimestampMicros <= lastPublishMicros) {
				return false;
			}
			lastPublishMicros = data.publishTimestampMicros;
			double capture = raw.timestampSeconds();
			if (
				!isPipelineReady()
					|| raw.tagCount() <= 0
					|| !isFinite(data.getRawPose())
					|| !Double.isFinite(capture)
					|| capture <= lastCaptureSeconds
					|| capture < Conversions.microSecondsToSeconds(validFromMicros)
			) {
				return false;
			}
			lastCaptureSeconds = capture;
			return true;
		}

	}

	private void configureCameraPose() {
		Pose3d calibration = cameraType == CameraType.MOVING ? Pose3d.kZero : robotRelativeCameraPose;
		LimelightHelpers.setCameraPose_RobotSpace(
			name,
			calibration.getX(),
			calibration.getY(),
			calibration.getZ(),
			Math.toDegrees(calibration.getRotation().getX()),
			Math.toDegrees(calibration.getRotation().getY()),
			Math.toDegrees(calibration.getRotation().getZ())
		);
	}

	private static double getTarget2dTimestampSeconds(LimelightTarget2dValues target2dValues) {
		return TimeUtil.getCurrentTimeSeconds()
			- Conversions.milliSecondsToSeconds(target2dValues.targetLatencyMilliseconds() + target2dValues.captureLatencyMilliseconds());
	}

	private static boolean doesObservationExist(DetectedObjectObservation detectedObjectObservation) {
		return !detectedObjectObservation.robotRelativeObjectTranslation().equals(Translation3d.kZero);
	}

}
