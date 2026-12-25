package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.RobotPoseObservation;
import frc.robot.vision.cameras.limelight.inputs.LimelightInputsSet;
import frc.robot.vision.cameras.limelight.inputs.MovingMT1InputsAutoLogged;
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
import java.util.Objects;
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
	private final Pose3d initialCameraPose;
	private double firstMeasuredSeconds = Double.POSITIVE_INFINITY;
	private Pose3d robotRelativeCameraPose;
	private final TimeInterpolatableBuffer<Pose3d> poseHistory;
	private final MovingMT1InputsAutoLogged movingInputs;
	private MovingMT1InputsAutoLogged pendingMT1;
	private long sampleMicros = -1;
	private long lastPublishMicros;
	private double lastCaptureSeconds;

	private final ArrayList<DetectedObjectObservation> neuralDetections;
	private final ArrayList<DetectedObjectObservation> colorDetections;

	private final LimelightInputsSet inputs;

	private RobotPoseObservation mt1PoseObservation;
	private RobotPoseObservation mt2PoseObservation;

	private Function<LimelightHelpers.RawDetection, Boolean> neuralDetectionFilter;
	private Function<LimelightHelpers.RawTarget, Boolean> colorDetectionFilter;
	private Filter mt1PoseFilter;
	private Filter mt2PoseFilter;

	private Supplier<StandardDeviations2D> calculateMT1StdDevs;
	private Supplier<StandardDeviations2D> calculateMT2StdDevs;

	private LimelightPipeline pipeline;

	/** Fixed cameras keep the existing Limelight calibration convention (right-positive Y, upward-positive pitch). */
	public Limelight(String name, String logPathPrefix, Pose3d robotRelativeCameraPose, LimelightPipeline pipeline) {
		this(name, logPathPrefix, robotRelativeCameraPose, null, CameraType.STILL, pipeline);
	}

	/**
	 * Configure the known starting pose once in WPILib coordinates (forward, left, up). The mechanism must stay there until the supplier returns
	 * its first measured pose in the same coordinates. Return null while waiting for feedback.
	 */
	public Limelight(
		String name,
		String logPathPrefix,
		Pose3d initialCameraPose,
		Supplier<Pose3d> cameraPoseSupplier,
		LimelightPipeline pipeline
	) {
		this(
			name,
			logPathPrefix,
			initialCameraPose,
			Objects.requireNonNull(cameraPoseSupplier, "cameraPoseSupplier"),
			CameraType.MOVING,
			pipeline
		);
	}

	private Limelight(
		String name,
		String logPathPrefix,
		Pose3d initialCameraPose,
		Supplier<Pose3d> cameraPoseSupplier,
		CameraType cameraType,
		LimelightPipeline pipeline
	) {
		this.name = name;
		this.logPath = logPathPrefix + "/" + name;

		this.cameraType = cameraType;
		this.cameraPoseSupplier = cameraPoseSupplier;
		this.initialCameraPose = Objects.requireNonNull(initialCameraPose, "initialCameraPose");
		if (cameraType == CameraType.MOVING && !isFinite(initialCameraPose)) {
			throw new IllegalArgumentException("Moving camera calibration must be finite");
		}
		this.robotRelativeCameraPose = initialCameraPose;
		// With identity calibration MT1 reports the field pose of the lens. Only the robot applies the moving offset.
		setRobotRelativeCameraPose(cameraType == CameraType.STILL ? robotRelativeCameraPose : Pose3d.kZero);
		this.poseHistory = cameraType == CameraType.MOVING ? TimeInterpolatableBuffer.createBuffer(2.0) : null;
		this.movingInputs = cameraType == CameraType.MOVING ? new MovingMT1InputsAutoLogged() : null;

		this.neuralDetections = new ArrayList<>();
		this.colorDetections = new ArrayList<>();

		this.mt1PoseObservation = new RobotPoseObservation();
		this.mt2PoseObservation = new RobotPoseObservation();

		this.inputs = new LimelightInputsSet();

		this.neuralDetectionFilter = rawDetection -> true;
		this.colorDetectionFilter = rawTarget -> true;
		this.mt1PoseFilter = Filter.nonFilteringFilter();
		this.mt2PoseFilter = supportsMT2() ? Filter.nonFilteringFilter() : Filter.alwaysFilteringFilter();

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
		if (pipeline.isUsingMT()) {
			if (cameraType == CameraType.MOVING) {
				updateMovingMT1();
				return;
			}
			inputs.mt1Inputs().mtRawData = LimelightHelpers.getBotPoseEstimate_wpiBlue(name);
			inputs.mt1Inputs().primaryTagPoseInCameraSpace = LimelightHelpers.getTargetPose3d_CameraSpace(name);
			Logger.processInputs(logPath + "/mt1Inputs", inputs.mt1Inputs());

			mt1PoseObservation = new RobotPoseObservation(
				getMT1RawData().timestampSeconds(),
				getMT1RawData().pose(),
				calculateMT1StdDevs.get(),
				name
			);
			if (doesObservationExist(mt1PoseObservation)) {
				Logger.recordOutput(logPath + "/mt1/poseObservation", mt1PoseObservation);
			}
		}
	}

	private static double movingCaptureSeconds(LimelightHelpers.PoseEstimate estimate) {
		// Match the mount clock's microsecond precision after subtracting camera latency.
		return Conversions.microSecondsToSeconds(Math.rint(estimate.timestampSeconds() * 1e6));
	}

	private void updateMovingMT1() {
		if (sampleMicros != Logger.getTimestamp()) {
			updateHardwareInputs();
		}
		mt1PoseObservation = null;
		var lensPose = readMovingMT1Pose();
		if (lensPose.isEmpty()) {
			return;
		}
		double capture = movingCaptureSeconds(getMT1RawData());
		var mount = getRobotRelativeCameraPoseAt(capture);
		if (mount.isEmpty()) {
			return;
		}
		// The zero calibration makes MT1 report the lens pose. Undo the measured robot-to-lens transform at exposure.
		Pose3d robotPose = lensPose.get().transformBy(new Transform3d(mount.get(), Pose3d.kZero));
		if (!isFinite(robotPose)) {
			return;
		}
		mt1PoseObservation = new RobotPoseObservation(capture, robotPose.toPose2d(), calculateMT1StdDevs.get(), name);
		Logger.recordOutput(logPath + "/mt1/poseObservation", mt1PoseObservation);
	}

	private Optional<Pose3d> readMovingMT1Pose() {
		movingInputs.read(name);
		Logger.processInputs(logPath + "/mt1Inputs", movingInputs);
		if (!inputs.hardwareInputs().connected) {
			return Optional.empty();
		}

		double now = Conversions.microSecondsToSeconds(sampleMicros);
		boolean pendingReady = pendingMT1 != null && lastCaptureSeconds <= now;
		var estimate = movingInputs.getEstimate();
		var lensPose = movingInputs.getRawPose();
		double capture = movingCaptureSeconds(estimate);
		boolean fresh = movingInputs.publishTimestampMicros > lastPublishMicros
			&& estimate.tagCount() > 0
			&& estimate.latency() >= 0
			&& Double.isFinite(capture)
			&& capture > lastCaptureSeconds
			&& isFinite(lensPose);
		if (fresh) {
			lastPublishMicros = movingInputs.publishTimestampMicros;
			lastCaptureSeconds = capture;
		}

		var frame = movingInputs;
		// Prefer the newest usable capture. Only defer frames newer than the latest mount sample.
		if (fresh && capture <= now) {
			pendingMT1 = null;
		} else if (pendingReady) {
			frame = pendingMT1;
			pendingMT1 = fresh ? movingInputs.clone() : null;
			estimate = frame.getEstimate();
			lensPose = frame.getRawPose();
		} else if (fresh) {
			pendingMT1 = movingInputs.clone();
			return Optional.empty();
		}
		inputs.mt1Inputs().mtRawData = estimate;
		inputs.mt1Inputs().primaryTagPoseInCameraSpace = frame.primaryTagPoseInCameraSpace;
		return pendingReady || fresh ? Optional.of(lensPose) : Optional.empty();
	}

	// Moving mounts are MT1-only, including while using the initial calibration.
	private boolean supportsMT2() {
		return cameraType == CameraType.STILL;
	}

	public void updateMT2() {
		if (supportsMT2() && pipeline.isUsingMT()) {
			inputs.mt2Inputs().mtRawData = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(name);
			inputs.mt2Inputs().primaryTagPoseInCameraSpace = LimelightHelpers.getTargetPose3d_CameraSpace(name);
			Logger.processInputs(logPath + "/mt2Inputs", inputs.mt2Inputs());

			mt2PoseObservation = new RobotPoseObservation(
				getMT2RawData().timestampSeconds(),
				getMT2RawData().pose(),
				calculateMT2StdDevs.get(),
				name
			);
			if (doesObservationExist(mt2PoseObservation)) {
				Logger.recordOutput(logPath + "/mt2/poseObservation", mt2PoseObservation);
			}
		}
	}

	public void updateHardwareInputs() {
		boolean wasConnected = inputs.hardwareInputs().connected;
		inputs.hardwareInputs().connected = LimelightHelpersAdditions.getIsConnected(name);
		inputs.hardwareInputs().temperatureCelsius = LimelightHelpersAdditions.getTemperatureCelsius(name);
		Logger.processInputs(logPath, inputs.hardwareInputs());
		if (cameraType == CameraType.STILL) {
			return;
		}
		long cycle = Logger.getTimestamp();
		if (inputs.hardwareInputs().connected && !wasConnected) {
			setRobotRelativeCameraPose(Pose3d.kZero);
			resetMovingMT1();
		}
		if (sampleMicros == cycle) {
			return;
		}
		sampleMicros = cycle;
		mt1PoseObservation = null;
		double sampleSeconds = Conversions.microSecondsToSeconds(cycle);
		Pose3d measured = cameraPoseSupplier.get();
		boolean starting = firstMeasuredSeconds == Double.POSITIVE_INFINITY;
		Pose3d sample = starting && measured == null ? initialCameraPose : measured;
		if (sample == null || !isFinite(sample)) {
			// Never interpolate across missing mechanism feedback.
			poseHistory.clear();
			return;
		}
		if (starting && measured != null) {
			firstMeasuredSeconds = sampleSeconds;
		}
		robotRelativeCameraPose = sample;
		poseHistory.addSample(sampleSeconds, sample);
		Logger.recordOutput(logPath + "/robotRelativeCameraPose", sample);
	}

	private void resetMovingMT1() {
		poseHistory.clear();
		pendingMT1 = null;
		mt1PoseObservation = null;
		lastPublishMicros = Logger.getTimestamp();
		lastCaptureSeconds = Double.NEGATIVE_INFINITY;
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
	Optional<Pose3d> getRobotRelativeCameraPoseAt(double timestampSeconds) {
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
		// A delayed frame captured before feedback began must not interpolate toward the first measurement.
		if (timestampSeconds < firstMeasuredSeconds) {
			return Optional.of(initialCameraPose);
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
		if (cameraType == CameraType.MOVING) {
			var filtered = Optional.ofNullable(mt1PoseObservation).filter(observation -> mt1PoseFilter.passesFilter());
			Logger.recordOutput(logPath + "/mt1/passesFilter", filtered.isPresent());
			return filtered;
		}
		Logger.recordOutput(logPath + "/mt1/passesFilter", mt1PoseFilter.passesFilter());
		if (pipeline.isUsingMT() && doesObservationExist(mt1PoseObservation) && mt1PoseFilter.passesFilter()) {
			return Optional.of(mt1PoseObservation);
		}
		return Optional.empty();
	}

	Pose2d getMT1RobotPose() {
		return mt1PoseObservation == null ? Pose2d.kZero : mt1PoseObservation.robotPose();
	}

	@Override
	public Optional<RobotPoseObservation> getOrientationRequiringRobotPose() {
		if (!supportsMT2()) {
			return Optional.empty();
		}
		Logger.recordOutput(logPath + "/mt2/passesFilter", mt2PoseFilter.passesFilter());
		if (pipeline.isUsingMT() && doesObservationExist(mt2PoseObservation) && mt2PoseFilter.passesFilter()) {
			return Optional.of(mt2PoseObservation);
		}
		return Optional.empty();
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
		if (!supportsMT2()) {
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
		if (cameraType == CameraType.MOVING && this.pipeline != pipeline) {
			resetMovingMT1();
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
		if (supportsMT2()) {
			this.mt2PoseFilter = mt2RobotPoseFilter;
		}
	}

	public void setMT1StdDevsCalculation(Supplier<StandardDeviations2D> calculateMT1StdDevs) {
		this.calculateMT1StdDevs = calculateMT1StdDevs;
	}

	public void setMT2StdDevsCalculation(Supplier<StandardDeviations2D> calculateMT2StdDevs) {
		if (supportsMT2()) {
			this.calculateMT2StdDevs = calculateMT2StdDevs;
		}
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
		return inputs.mt1Inputs().primaryTagPoseInCameraSpace;
	}

	protected Pose3d getMT2PrimaryTagPoseInCameraSpace() {
		return inputs.mt2Inputs().primaryTagPoseInCameraSpace;
	}

	protected LimelightHelpers.PoseEstimate getMT1RawData() {
		return inputs.mt1Inputs().mtRawData;
	}

	protected LimelightHelpers.PoseEstimate getMT2RawData() {
		return inputs.mt2Inputs().mtRawData;
	}

	private void setRobotRelativeCameraPose(Pose3d robotRelativeCameraPose) {
		LimelightHelpers.setCameraPose_RobotSpace(
			name,
			robotRelativeCameraPose.getX(),
			robotRelativeCameraPose.getY(),
			robotRelativeCameraPose.getZ(),
			Math.toDegrees(robotRelativeCameraPose.getRotation().getX()),
			Math.toDegrees(robotRelativeCameraPose.getRotation().getY()),
			Math.toDegrees(robotRelativeCameraPose.getRotation().getZ())
		);
	}

	private static double getTarget2dTimestampSeconds(LimelightTarget2dValues target2dValues) {
		return TimeUtil.getCurrentTimeSeconds()
			- Conversions.milliSecondsToSeconds(target2dValues.targetLatencyMilliseconds() + target2dValues.captureLatencyMilliseconds());
	}

	private static boolean doesObservationExist(DetectedObjectObservation detectedObjectObservation) {
		return !detectedObjectObservation.robotRelativeObjectTranslation().equals(Translation3d.kZero);
	}

	private static boolean doesObservationExist(RobotPoseObservation robotPoseObservation) {
		return !robotPoseObservation.robotPose().equals(Pose2d.kZero);
	}

}
