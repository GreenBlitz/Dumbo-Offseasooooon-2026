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
import frc.utils.limelight.LimelightHelpers.RawFiducial;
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

	private static final int MT1_LATENCY_INDEX = 6;
	private static final int MT1_TAG_COUNT_INDEX = 7;
	private static final int MT1_HEADER_SIZE = 11;
	private static final int FIDUCIAL_SIZE = 7;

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
	private long lastDisconnectMicros;
	private long lastPublishMicros;
	private double captureCutoffSeconds;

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
	 * Supply the calibrated starting pose in WPILib coordinates (forward, left, up). The mechanism must stay there until the supplier returns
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
				if (!updateMovingMT1Inputs()) {
					return;
				}
			} else {
				inputs.mt1Inputs().mtRawData = LimelightHelpers.getBotPoseEstimate_wpiBlue(name);
				inputs.mt1Inputs().primaryTagPoseInCameraSpace = LimelightHelpers.getTargetPose3d_CameraSpace(name);
				Logger.processInputs(logPath + "/mt1Inputs", inputs.mt1Inputs());
			}

			mt1PoseObservation = new RobotPoseObservation(
				getMT1RawData().timestampSeconds(),
				getMT1RawData().pose(),
				calculateMT1StdDevs.get(),
				name
			);
			if (cameraType == CameraType.MOVING || doesObservationExist(mt1PoseObservation)) {
				Logger.recordOutput(logPath + "/mt1/poseObservation", mt1PoseObservation);
			}
		}
	}

	private boolean updateMovingMT1Inputs() {
		if (sampleMicros != Logger.getTimestamp()) {
			updateHardwareInputs();
		}
		mt1PoseObservation = null;
		if (!Logger.hasReplaySource()) {
			var botPose = LimelightHelpers.getLimelightDoubleArrayEntry(name, "botpose_wpiblue").getAtomic();
			movingInputs.botPose = botPose.value;
			movingInputs.publishTimestampMicros = botPose.timestamp;
			movingInputs.primaryTagPoseInCameraSpace = LimelightHelpers.getTargetPose3d_CameraSpace(name);
			var cameraPose = LimelightHelpers.getLimelightDoubleArrayEntry(name, "camerapose_robotspace").getAtomic();
			movingInputs.cameraPoseRobotSpace = cameraPose.value;
			movingInputs.cameraPoseTimestampMicros = cameraPose.timestamp;
		}
		Logger.processInputs(logPath + "/mt1Inputs", movingInputs);
		if (!inputs.hardwareInputs().connected || !hasZeroCameraPose()) {
			pendingMT1 = null;
			captureCutoffSeconds = Double.NEGATIVE_INFINITY;
			return false;
		}
		// Only the first zero readback after a reset or calibration change sets the cutoff for delayed frames.
		if (captureCutoffSeconds == Double.NEGATIVE_INFINITY) {
			captureCutoffSeconds = Conversions.microSecondsToSeconds(movingInputs.cameraPoseTimestampMicros);
		}

		double now = Conversions.microSecondsToSeconds(sampleMicros);
		double[] data = movingInputs.botPose;
		double capture = getMovingMT1TimestampSeconds(movingInputs);
		Pose3d lensPose = LimelightHelpers.toPose3D(data);
		boolean pendingReady = pendingMT1 != null && getMovingMT1TimestampSeconds(pendingMT1) <= now;
		boolean fresh = movingInputs.publishTimestampMicros > lastPublishMicros
			&& data.length >= MT1_HEADER_SIZE
			&& (int) data[MT1_TAG_COUNT_INDEX] > 0
			&& data[MT1_LATENCY_INDEX] >= 0
			&& Double.isFinite(capture)
			&& capture > captureCutoffSeconds
			&& isFinite(lensPose);
		if (fresh) {
			lastPublishMicros = movingInputs.publishTimestampMicros;
			captureCutoffSeconds = capture;
		}

		var selected = movingInputs;
		// Prefer the newest usable capture. Only defer frames newer than the latest mount sample.
		if (fresh && capture <= now) {
			pendingMT1 = null;
		} else if (pendingReady) {
			selected = pendingMT1;
			pendingMT1 = fresh ? movingInputs.clone() : null;
			capture = getMovingMT1TimestampSeconds(selected);
			lensPose = LimelightHelpers.toPose3D(selected.botPose);
		} else if (fresh) {
			pendingMT1 = movingInputs.clone();
			return false;
		}
		var robotPose = pendingReady || fresh ? compensateMovingMT1Pose(lensPose, capture) : Optional.<Pose2d>empty();
		inputs.mt1Inputs().mtRawData = getMovingMT1Estimate(selected.botPose, capture, robotPose.orElse(Pose2d.kZero));
		inputs.mt1Inputs().primaryTagPoseInCameraSpace = selected.primaryTagPoseInCameraSpace;
		return robotPose.isPresent();
	}

	private boolean hasZeroCameraPose() {
		if (movingInputs.cameraPoseTimestampMicros <= lastDisconnectMicros || movingInputs.cameraPoseRobotSpace.length != 6) {
			return false;
		}
		for (double component : movingInputs.cameraPoseRobotSpace) {
			if (component != 0.0) {
				return false;
			}
		}
		return true;
	}

	private Optional<Pose2d> compensateMovingMT1Pose(Pose3d lensPose, double capture) {
		return getRobotRelativeCameraPoseAt(capture).map(mount -> lensPose.transformBy(new Transform3d(mount, Pose3d.kZero)))
			.filter(Limelight::isFinite)
			.map(Pose3d::toPose2d);
	}

	private static double getMovingMT1TimestampSeconds(MovingMT1InputsAutoLogged inputs) {
		if (inputs.botPose.length < MT1_HEADER_SIZE) {
			return 0;
		}
		return Conversions.microSecondsToSeconds(inputs.publishTimestampMicros - inputs.botPose[MT1_LATENCY_INDEX] * 1000.0);
	}

	// Use the selected botpose_wpiblue data. Reading the Limelight again could return a newer capture.
	private static PoseEstimate getMovingMT1Estimate(double[] data, double capture, Pose2d robotPose) {
		if (data.length < MT1_HEADER_SIZE) {
			return new PoseEstimate();
		}
		int tagCount = (int) data[MT1_TAG_COUNT_INDEX];
		RawFiducial[] tags = getMovingMT1Fiducials(data, tagCount);
		return new PoseEstimate(robotPose, capture, data[MT1_LATENCY_INDEX], tagCount, data[8], data[9], data[10], tags, false);
	}

	private static RawFiducial[] getMovingMT1Fiducials(double[] data, int count) {
		if (count <= 0 || data.length != MT1_HEADER_SIZE + (long) count * FIDUCIAL_SIZE) {
			return new RawFiducial[0];
		}
		RawFiducial[] tags = new RawFiducial[count];
		for (int i = 0; i < count; i++) {
			int offset = MT1_HEADER_SIZE + i * FIDUCIAL_SIZE;
			tags[i] = new RawFiducial(
				(int) data[offset],
				data[offset + 1],
				data[offset + 2],
				data[offset + 3],
				data[offset + 4],
				data[offset + 5],
				data[offset + 6]
			);
		}
		return tags;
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
		} else if (!inputs.hardwareInputs().connected && wasConnected) {
			lastDisconnectMicros = cycle;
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
		captureCutoffSeconds = Double.NEGATIVE_INFINITY;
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
