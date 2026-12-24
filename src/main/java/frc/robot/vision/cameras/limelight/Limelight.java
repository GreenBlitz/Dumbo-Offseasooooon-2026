package frc.robot.vision.cameras.limelight;

import edu.wpi.first.math.geometry.*;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.RobotPoseObservation;
import frc.robot.vision.cameras.CameraMount;
import frc.robot.vision.cameras.limelight.inputs.LimelightInputsSet;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.interfaces.OrientationRequiringRobotPoseSupplier;
import frc.robot.vision.interfaces.IndependentRobotPoseSupplier;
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

	private RobotPoseObservation mt1PoseObservation;
	private RobotPoseObservation mt2PoseObservation;

	private Function<LimelightHelpers.RawDetection, Boolean> neuralDetectionFilter;
	private Function<LimelightHelpers.RawTarget, Boolean> colorDetectionFilter;
	private Filter mt1PoseFilter;
	private Filter mt2PoseFilter;

	private Supplier<StandardDeviations2D> calculateMT1StdDevs;
	private Supplier<StandardDeviations2D> calculateMT2StdDevs;

	private LimelightPipeline pipeline;

	public Limelight(String name, String logPathPrefix, Pose3d robotRelativeCameraPose, LimelightPipeline pipeline) {
		this(name, logPathPrefix, CameraMount.fixed(LimelightMount.convertCoordinates(robotRelativeCameraPose)), pipeline);
	}

	/**
	 * Supply the measured camera pose in Limelight calibration coordinates (forward, right, up in meters, positive pitch up). Call
	 * {@link #updateHardwareInputs()} after updating the mechanism each cycle. The initial pose stays configured on the camera so delayed frames
	 * can be corrected locally.
	 */
	public Limelight(String name, String logPathPrefix, Supplier<Pose3d> robotRelativeCameraPoseSupplier, LimelightPipeline pipeline) {
		this(name, logPathPrefix, CameraMount.moving(() -> LimelightMount.convertCoordinates(robotRelativeCameraPoseSupplier.get())), pipeline);
	}

	/** A composed mount uses WPILib coordinates. Limelight calibration conversion happens at the camera boundary. */
	public Limelight(String name, String logPathPrefix, CameraMount mount, LimelightPipeline pipeline) {
		this.name = name;
		this.logPath = logPathPrefix + "/" + name;
		this.mount = new LimelightMount(mount);
		configureReferenceMount(this.mount.getCurrentPose());

		this.neuralDetections = new ArrayList<>();
		this.colorDetections = new ArrayList<>();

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

			TimestampedDoubleArray frame = LimelightHelpers.getLimelightDoubleArrayEntry(name, "t2d").getAtomic();
			inputs.neuralDetectionInputs().target2dValues = LimelightTarget2dValues.fromArray(frame.value);
			inputs.neuralDetectionInputs().captureTimestampSeconds = getTarget2dValues().getCaptureTimestampSeconds(frame.timestamp);
			inputs.neuralDetectionInputs().rawDetections = LimelightHelpers.getRawDetections(name);
			Logger.processInputs(logPath + "/neuralDetectionInputs", inputs.neuralDetectionInputs());

			double timestamp = inputs.neuralDetectionInputs().captureTimestampSeconds;
			Optional<Pose3d> capturePose = mount.getPoseAt(timestamp);
			if (getTarget2dValues().isValid() && capturePose.isPresent()) {
				for (LimelightHelpers.RawDetection rawDetection : getRawDetections()) {
					if (neuralDetectionFilter.apply(rawDetection)) {
						pipeline.getDetectedObjectType(rawDetection.classId()).ifPresent(objectType -> {
							DetectedObjectObservation observation = ObjectDetectionMath.getDetectedObjectObservation(
								capturePose.get(),
								objectType,
								Angle2d.fromDegrees(rawDetection.txnc()),
								Angle2d.fromDegrees(rawDetection.tync()),
								timestamp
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

			TimestampedDoubleArray frame = LimelightHelpers.getLimelightDoubleArrayEntry(name, "t2d").getAtomic();
			inputs.colorDetectionInputs().target2dValues = LimelightTarget2dValues.fromArray(frame.value);
			inputs.colorDetectionInputs().captureTimestampSeconds = getTarget2dValues().getCaptureTimestampSeconds(frame.timestamp);
			inputs.colorDetectionInputs().rawTargets = LimelightHelpers.getRawTargets(name);
			Logger.processInputs(logPath + "/colorDetectionInputs", inputs.colorDetectionInputs());

			double timestamp = inputs.colorDetectionInputs().captureTimestampSeconds;
			Optional<Pose3d> capturePose = mount.getPoseAt(timestamp);
			if (getTarget2dValues().isValid() && capturePose.isPresent()) {
				for (LimelightHelpers.RawTarget rawTarget : getRawTargets()) {
					if (colorDetectionFilter.apply(rawTarget)) {
						pipeline.getDetectedObjectType(0).ifPresent(objectType -> {
							DetectedObjectObservation observation = ObjectDetectionMath.getDetectedObjectObservation(
								capturePose.get(),
								objectType,
								Angle2d.fromDegrees(rawTarget.txnc()),
								Angle2d.fromDegrees(rawTarget.tync()),
								timestamp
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
			inputs.mt1Inputs().mtRawData = getMegaTagEstimate(false);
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

	public void updateMT2() {
		if (pipeline.isUsingMT()) {
			inputs.mt2Inputs().mtRawData = getMegaTagEstimate(true);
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
		mount.update();
		inputs.hardwareInputs().connected = LimelightHelpersAdditions.getIsConnected(name);
		inputs.hardwareInputs().temperatureCelsius = LimelightHelpersAdditions.getTemperatureCelsius(name);
		Logger.processInputs(logPath, inputs.hardwareInputs());
	}

	public String getName() {
		return name;
	}

	public CameraType getCameraType() {
		return mount.getType();
	}

	/** Returns the latest sample in Limelight calibration coordinates (forward, right, up). */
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
		Logger.recordOutput(logPath + "/mt1/passesFilter", mt1PoseFilter.passesFilter());
		if (pipeline.isUsingMT() && doesObservationExist(mt1PoseObservation) && mt1PoseFilter.passesFilter()) {
			return Optional.of(mt1PoseObservation);
		}
		return Optional.empty();
	}

	@Override
	public Optional<RobotPoseObservation> getOrientationRequiringRobotPose() {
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
		Rotation3d referenceOrientation = mount.getReferenceOrientation(robotOrientation);
		LimelightHelpers.SetRobotOrientation(
			name,
			Math.toDegrees(referenceOrientation.getZ()),
			0,
			Math.toDegrees(referenceOrientation.getY()),
			0,
			Math.toDegrees(referenceOrientation.getX()),
			0
		);
	}

	public void setPipeline(LimelightPipeline pipeline) {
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

	private LimelightHelpers.PoseEstimate getMegaTagEstimate(boolean isMegaTag2) {
		String entry = isMegaTag2 ? "botpose_orb_wpiblue" : "botpose_wpiblue";
		TimestampedDoubleArray frame = LimelightHelpers.getLimelightDoubleArrayEntry(name, entry).getAtomic();
		LimelightHelpers.PoseEstimate estimate = LimelightHelpers.getBotPoseEstimate(frame, isMegaTag2);
		if (mount.getType() == CameraType.STILL) {
			return estimate;
		}
		if (estimate.tagCount() <= 0) {
			return new LimelightHelpers.PoseEstimate();
		}

		Optional<Pose3d> robotPose = mount.getRobotPoseAt(LimelightHelpers.toPose3D(frame.value), estimate.timestampSeconds());
		if (robotPose.isEmpty()) {
			return new LimelightHelpers.PoseEstimate();
		}
		return new LimelightHelpers.PoseEstimate(
			robotPose.get().toPose2d(),
			estimate.timestampSeconds(),
			estimate.latency(),
			estimate.tagCount(),
			estimate.tagSpan(),
			estimate.avgTagDist(),
			estimate.avgTagArea(),
			estimate.rawFiducials(),
			isMegaTag2
		);
	}

	private void configureReferenceMount(Pose3d robotRelativeCameraPose) {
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

	private static boolean doesObservationExist(DetectedObjectObservation detectedObjectObservation) {
		return !detectedObjectObservation.robotRelativeObjectTranslation().equals(Translation3d.kZero);
	}

	private static boolean doesObservationExist(RobotPoseObservation robotPoseObservation) {
		return !robotPoseObservation.robotPose().equals(Pose2d.kZero);
	}

}
