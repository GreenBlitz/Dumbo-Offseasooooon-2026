// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.RobotManager;
import frc.robot.hardware.phoenix6.angleencoder.CANCoderEncoder;
import frc.robot.imu.IMUWrapper;
import frc.robot.hardware.phoenix6.BusChain;
import frc.robot.poseestimator.IPoseEstimator;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorConstants;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorWrapper;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.constants.endeffector.EndEffectorConstants;
import frc.robot.subsystems.arm.DynamicMotionMagicArm;
import frc.robot.subsystems.constants.arm.ArmConstants;
import frc.robot.subsystems.constants.pivot.PivotConstants;
import frc.robot.subsystems.constants.pivotrollers.PivotRollersConstants;
import frc.robot.subsystems.roller.Roller;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.factories.constants.SwerveConstantsFactory;
import frc.robot.imu.factories.IMUFactory;
import frc.robot.subsystems.swerve.factories.modules.ModulesFactory;
import frc.robot.vision.cameras.limelight.Limelight;
import frc.robot.vision.cameras.limelight.LimelightFilters;
import frc.robot.vision.cameras.limelight.LimelightPipeline;
import frc.robot.vision.cameras.limelight.LimelightStdDevCalculations;
import frc.utils.angle2d.Angle2d;
import frc.utils.auto.PathPlannerAutoWrapper;
import frc.utils.battery.BatteryUtil;
import frc.utils.brakestate.BrakeMode;
import frc.utils.brakestate.BrakeStateManager;

import java.util.List;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very little robot logic should
 * actually be handled in the {@link RobotManager} periodic methods (other than the scheduler calls). Instead, the structure of the robot
 * (including subsystems, commands, and trigger mappings) should be declared here.
 */
public class Robot {

	public static final RobotType ROBOT_TYPE = RobotType.determineRobotType(false);

	private final Swerve swerve;
	private final Arm pivot;
	private final DynamicMotionMagicArm arm;
	private final Roller pivotRollers;
	private final Roller endEffector;

	private final CANCoderEncoder armCanCoder;

	private final IMUWrapper imu;
	private final IPoseEstimator poseEstimator;
	private final List<Limelight> limelights;

	private final Limelight limelightBack;
	private final Limelight limelightFront;
	private final Limelight limelightElevator;

	public Robot() {
		BatteryUtil.scheduleLimiter();

		this.imu = IMUFactory.createIMUWrapper("IMU/");
		this.swerve = new Swerve(
			SwerveConstantsFactory.create(RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Swerve"),
			ModulesFactory.create(RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Swerve"),
			imu
		);
		BrakeStateManager.add(() -> swerve.getModules().setBrake(true), () -> swerve.getModules().setBrake(false));

		this.pivot = PivotConstants.createPivot();
		pivot.setPosition(PivotConstants.MINIMUM_POSITION);
		BrakeStateManager.add(() -> pivot.setBrake(true), () -> pivot.setBrake(false));

		this.pivotRollers = PivotRollersConstants.createPivotRollers();
		BrakeStateManager.add(() -> pivotRollers.setBrake(true), () -> pivotRollers.setBrake(false));

		this.endEffector = EndEffectorConstants.createEndEffector();
		BrakeStateManager.add(() -> endEffector.setBrake(true), () -> endEffector.setBrake(false));

		this.armCanCoder = ArmConstants.createArmCanCoder();
		this.arm = ArmConstants.createArm(armCanCoder);
		arm.setPosition(armCanCoder.getPosition());
		BrakeStateManager.add(() -> arm.setBrake(true), () -> arm.setBrake(false));

		this.poseEstimator = new WPILibPoseEstimatorWrapper(
			WPILibPoseEstimatorConstants.WPILIB_POSEESTIMATOR_LOGPATH,
			swerve.getKinematics(),
			swerve.getModules().getWheelPositions(0),
			swerve.getModules().getCurrentStates(),
			imu.getLatestOrientation(),
			imu.getLatestAccelerationG(),
			imu.getWrappedYaw().getTimestamp()
		);

		this.limelightFront = new Limelight(
			"limelight-front",
			Limelight.DEFAULT_LOG_PATH_PREFIX,
			new Pose3d(new Translation3d(0, 0, 0), new Rotation3d(Math.toRadians(0), Math.toRadians(0), Math.toRadians(0))),
			LimelightPipeline.APRIL_TAG
		);

		this.limelightBack = new Limelight(
			"limelight-back",
			Limelight.DEFAULT_LOG_PATH_PREFIX,
			new Pose3d(new Translation3d(0, 0, 0), new Rotation3d(Math.toRadians(0), Math.toRadians(0), Math.toRadians(0))),
			LimelightPipeline.NEURAL_DETECTION
		);

		this.limelightElevator = new Limelight(
			"limelight-elevator",
			Limelight.DEFAULT_LOG_PATH_PREFIX,
			new Pose3d(
				// elevator position logic
				new Translation3d(0, 0, 0),
				new Rotation3d(Math.toRadians(0), Math.toRadians(0), Math.toRadians(0))
			),
			LimelightPipeline.APRIL_TAG
		);

		this.limelights = List.of(limelightFront, limelightBack, limelightElevator);

		limelights.forEach(
			limelight -> limelight.setMT1StdDevsCalculation(
				LimelightStdDevCalculations.getMT1StdDevsCalculation(
					limelight,
					RobotConstants.DEFAULT_TAG_DISTANCE_FACTORS,
					RobotConstants.DEFAULT_STD_DEV_FACTORS,
					RobotConstants.DEFAULT_VISIBLE_TAGS_EXPONENTS,
					RobotConstants.DEFAULT_STD_DEV_ADDITIONS
				)
			)
		);
		limelights
			.forEach(
				limelight -> limelight.setMT1PoseFilter(
					LimelightFilters.megaTag1Filter(
						limelight,
						timestamp -> poseEstimator.getEstimatedPoseAtTimestamp(timestamp)
							.map(pose -> Angle2d.fromRotation2d(pose.getRotation())),
						poseEstimator::isIMUOffsetCalibrated,
						LimelightFilters.DEFAULT_IN_FIELD_TOLERANCE_METERS,
						LimelightFilters.DEFAULT_YAW_AT_ANGLE_TOLERANCE
					)
				)
			);

		swerve.setHeadingSupplier(() -> Angle2d.fromRotation2d(poseEstimator.getEstimatedPose().getRotation()));

		configureBrakeStateChooser();
	}

	public void updateSubsystems() {
		swerve.update();
		pivot.update();
		pivotRollers.update();
		endEffector.update();
		arm.update();
	}

	public void periodic() {
		BusChain.refreshAll();

		imu.updateIMU();
		armCanCoder.update();
		updateSubsystems();
		poseEstimator.updateOdometry(swerve.getAllOdometryData());

		getLimelights().forEach(Limelight::updateHardwareInputs);
		getLimelights().forEach(Limelight::updateMT1);
		getLimelights().forEach(limelight -> limelight.getIndependentRobotPose().ifPresent(poseEstimator::updateVision));

		poseEstimator.log();

		BatteryUtil.logStatus();
		BusChain.logChainsStatuses();
		CommandScheduler.getInstance().run(); // Should be last
	}

	public IPoseEstimator getPoseEstimator() {
		return poseEstimator;
	}

	public Limelight getLimelightElevator() {
		return limelightElevator;
	}

	public Limelight getLimelightBack() {
		return limelightBack;
	}

	public Limelight getLimelightFront() {
		return limelightFront;
	}

	public Swerve getSwerve() {
		return swerve;
	}

	public Arm getPivot() {
		return pivot;
	}

	public Roller getPivotRollers() {
		return pivotRollers;
	}

	public Roller getEndEffector() {
		return endEffector;
	}

	public DynamicMotionMagicArm getArm() {
		return arm;
	}

	public List<Limelight> getLimelights() {
		return limelights;
	}

	public PathPlannerAutoWrapper getAutonomousCommand() {
		return new PathPlannerAutoWrapper();
	}

	private void configureBrakeStateChooser() {
		SendableChooser<BrakeMode> brakeStateChooser = new SendableChooser<>();
		brakeStateChooser.setDefaultOption("Coast", BrakeMode.COAST);
		brakeStateChooser.addOption("Brake", BrakeMode.BRAKE);
		SmartDashboard.putData("BrakeState", brakeStateChooser);
		brakeStateChooser.onChange(BrakeStateManager::setBrakeMode);
	}

}
