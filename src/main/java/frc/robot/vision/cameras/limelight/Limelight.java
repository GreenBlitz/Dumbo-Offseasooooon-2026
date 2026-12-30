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
import frc.utils.limelight.LimelightHelpers.PoseEstimate;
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

	private static final double POSE_HISTORY_BUFFER_SECONDS = 2.0;

	private final String name;
	private final String logPath;
	private final CameraType cameraType;
	private final Supplier<Pose3d> cameraPoseSupplier;
	private final TimeInterpolatableBuffer<Pose3d> poseHistory;
	private final MovingMT1InputsAutoLogged movingMT1Inputs;

	private Pose3d robotRelativeCameraPose;
	private PoseEstimate mt1RawData;
	private double lastMovingMT1TimestampSeconds = Double.NEGATIVE_INFINITY;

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
	 * Set all six camera pose values to zero in the Limelight web UI. A zero NetworkTables override falls back to those values.
	 *
	 * Supply the measured robot-to-camera pose in WPILib coordinates (forward, left, up), or null while feedback is unavailable.
	 */
	public Limelight(String name, String logPathPrefix, Supplier<Pose3d> cameraPoseSupplier, LimelightPipeline pipeline) {
		this(name, logPathPrefix, Pose3d.kZero, Objects.requireNonNull(cameraPoseSupplier, "cameraPoseSupplier"), CameraType.MOVING, pipeline);
	}

	private Limelight(
		String name,
		String logPathPrefix,
		Pose3d robotRelativeCameraPose,
		Supplier<Pose3d> cameraPoseSupplier,
		CameraType cameraType,
		LimelightPipeline pipeline
	) {
		this.name = name;
		this.logPath = logPathPrefix + "/" + name;

		this.cameraType = cameraType;
		this.cameraPoseSupplier = cameraPoseSupplier;
		this.robotRelativeCameraPose = robotRelativeCameraPose;
		// With identity calibration MT1 reports the field pose of the lens. Only the robot applies the moving offset.
		setRobotRelativeCameraPose(cameraType == CameraType.STILL ? robotRelativeCameraPose : Pose3d.kZero);
		this.poseHistory = cameraType == CameraType.MOVING ? TimeInterpolatableBuffer.createBuffer(POSE_HISTORY_BUFFER_SECONDS) : null;
		this.movingMT1Inputs = cameraType == CameraType.MOVING ? new MovingMT1InputsAutoLogged() : null;

		this.neuralDetections = new ArrayList<>();
		this.colorDetections = new ArrayList<>();

		this.mt1RawData = new PoseEstimate();
		this.mt1PoseObservation = new RobotPoseObservation();
		this.mt2PoseObservation = new RobotPoseObservation();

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
		if (pipeline.isUsingMT()) {
			if (cameraType == CameraType.MOVING) {
				updateMovingMT1();
			} else {
				inputs.mt1Inputs().mtRawData = LimelightHelpers.getBotPoseEstimate_wpiBlue(name);
				inputs.mt1Inputs().primaryTagPoseInCameraSpace = LimelightHelpers.getTargetPose3d_CameraSpace(name);
				Logger.processInputs(logPath + "/mt1Inputs", inputs.mt1Inputs());
				mt1RawData = inputs.mt1Inputs().mtRawData;
			}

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

	private void updateMovingMT1() {
		if (!Logger.hasReplaySource()) {
			readMovingMT1Inputs();
		}
		Logger.processInputs(logPath + "/mt1Inputs", movingMT1Inputs);

		PoseEstimate rawEstimate = movingMT1Inputs.mtRawData;
		if (!inputs.hardwareInputs().connected || !movingMT1Inputs.isZeroCameraPoseConfirmed) {
			poseHistory.clear();
			mt1RawData = withPose(rawEstimate, Pose2d.kZero);
			return;
		}

		Optional<Pose2d> compensatedRobotPose = Optional.empty();
		if (rawEstimate.tagCount() > 0 && rawEstimate.latency() >= 0 && rawEstimate.timestampSeconds() > lastMovingMT1TimestampSeconds) {
			compensatedRobotPose = getRobotRelativeCameraPoseAt(rawEstimate.timestampSeconds())
				.map(mountPose -> movingMT1Inputs.lensPose.transformBy(new Transform3d(mountPose, Pose3d.kZero)).toPose2d());
			if (compensatedRobotPose.isPresent()) {
				lastMovingMT1TimestampSeconds = rawEstimate.timestampSeconds();
			}
		}

		mt1RawData = withPose(rawEstimate, compensatedRobotPose.orElse(Pose2d.kZero));
	}

	private void readMovingMT1Inputs() {
		var botPoseEntry = LimelightHelpers.getLimelightDoubleArrayEntry(name, "botpose_wpiblue");
		long timestampBefore = botPoseEntry.getAtomic().timestamp;
		PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(name);
		var atomicPose = botPoseEntry.getAtomic();
		if (atomicPose.timestamp != timestampBefore) {
			estimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(name);
			atomicPose = botPoseEntry.getAtomic();
		}
		movingMT1Inputs.mtRawData = estimate;
		movingMT1Inputs.lensPose = LimelightHelpers.toPose3D(atomicPose.value);
		movingMT1Inputs.primaryTagPoseInCameraSpace = LimelightHelpers.getTargetPose3d_CameraSpace(name);
		movingMT1Inputs.isZeroCameraPoseConfirmed = hasZeroOnDeviceCameraPose();
	}

	private boolean hasZeroOnDeviceCameraPose() {
		double[] cameraPose = LimelightHelpers.getLimelightNTDoubleArray(name, "camerapose_robotspace");
		if (cameraPose.length != 6) {
			return false;
		}
		for (double component : cameraPose) {
			if (component != 0.0) {
				return false;
			}
		}
		return true;
	}

	private static PoseEstimate withPose(PoseEstimate estimate, Pose2d pose) {
		return new PoseEstimate(
			pose,
			estimate.timestampSeconds(),
			estimate.latency(),
			estimate.tagCount(),
			estimate.tagSpan(),
			estimate.avgTagDist(),
			estimate.avgTagArea(),
			estimate.rawFiducials(),
			estimate.isMegaTag2()
		);
	}

	public void updateMT2() {
		if (cameraType == CameraType.STILL && pipeline.isUsingMT()) {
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
		if (!inputs.hardwareInputs().connected) {
			resetMovingMT1();
			return;
		}
		if (!wasConnected) {
			setRobotRelativeCameraPose(Pose3d.kZero);
			resetMovingMT1();
		}
		Pose3d sample = cameraPoseSupplier.get();
		if (sample == null) {
			resetMovingMT1();
			return;
		}
		robotRelativeCameraPose = sample;
		poseHistory.addSample(Conversions.microSecondsToSeconds(Logger.getTimestamp()), sample);
		Logger.recordOutput(logPath + "/robotRelativeCameraPose", sample);
	}

	private void resetMovingMT1() {
		poseHistory.clear();
		mt1RawData = new PoseEstimate();
		mt1PoseObservation = new RobotPoseObservation();
	}

	public CameraType getCameraType() {
		return cameraType;
	}

	/** WPILib clamps samples outside the buffer. Reject them instead of substituting the wrong camera position. */
	Optional<Pose3d> getRobotRelativeCameraPoseAt(double timestampSeconds) {
		if (cameraType == CameraType.STILL) {
			return Optional.of(robotRelativeCameraPose);
		}
		var samples = poseHistory.getInternalBuffer();
		if (samples.isEmpty() || !(timestampSeconds >= samples.firstKey() && timestampSeconds <= samples.lastKey())) {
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
		Logger.recordOutput(logPath + "/mt1/passesFilter", mt1PoseFilter.passesFilter());
		if (pipeline.isUsingMT() && doesObservationExist(mt1PoseObservation) && mt1PoseFilter.passesFilter()) {
			return Optional.of(mt1PoseObservation);
		}
		return Optional.empty();
	}

	@Override
	public Optional<RobotPoseObservation> getOrientationRequiringRobotPose() {
		if (cameraType == CameraType.MOVING) {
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
		return cameraType == CameraType.MOVING ? movingMT1Inputs.primaryTagPoseInCameraSpace : inputs.mt1Inputs().primaryTagPoseInCameraSpace;
	}

	protected Pose3d getMT2PrimaryTagPoseInCameraSpace() {
		return inputs.mt2Inputs().primaryTagPoseInCameraSpace;
	}

	protected LimelightHelpers.PoseEstimate getMT1RawData() {
		return mt1RawData;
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
