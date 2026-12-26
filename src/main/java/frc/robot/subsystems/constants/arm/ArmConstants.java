package frc.robot.subsystems.constants.arm;

import edu.wpi.first.math.interpolation.InverseInterpolator;
import frc.utils.InterpolationMap;
import frc.utils.angle2d.Angle2d;

import java.util.Map;

public class ArmConstants {

	public static final Angle2d POSITION_OFFSET = Angle2d.fromDegrees(-16); // was 26

	public static final Angle2d FORWARD_SOFTWARE_LIMIT = Angle2d.fromDegrees(231 + POSITION_OFFSET.getDegrees());
	public static final Angle2d MAXIMUM_POSITION = Angle2d.fromDegrees(246 + POSITION_OFFSET.getDegrees());
	public static final Angle2d ELEVATOR_CLOSED_REVERSED_SOFTWARE_LIMIT = Angle2d.fromDegrees(-8 + POSITION_OFFSET.getDegrees());
	public static final Angle2d ELEVATOR_OPEN_REVERSED_SOFTWARE_LIMIT = Angle2d.fromDegrees(-24 + POSITION_OFFSET.getDegrees());
	public static final double ELEVATOR_HEIGHT_METERS_TO_CHANGE_SOFT_LIMIT = 0.3;
	public static final double LENGTH_METERS = 0.3;
	public static final double MASS_KG = 5;

	public static final Angle2d CRUISE_VELOCITY_ANGLES_PER_SECOND = Angle2d.fromRotations(3);
	public static final Angle2d ACCELERATION_ANGLES_PER_SECOND_SQUARED = Angle2d.fromRotations(3);

	public static final double DEFAULT_ARBITRARY_FEED_FORWARD = 0;
	public static final double CALIBRATION_MAX_POWER = 0.2;

	public static final Angle2d POSITION_TOLERANCE = Angle2d.fromDegrees(1.5);
	public static final Angle2d ALGAE_TRANSFER_POSITION_TOLERANCE = Angle2d.fromDegrees(5);
	public static final Angle2d ALGAE_RELEASE_POSITION_TOLERANCE = Angle2d.fromDegrees(10);

	public static final InterpolationMap<Double, Angle2d> CORAL_SCORE_DISTANCE_ANGLE_MAP = new InterpolationMap<>(
		InverseInterpolator.forDouble(),
		InterpolationMap.interpolatorForAngle2d(),
		Map.of(
			0.0,
			Angle2d.fromDegrees(0),
			0.48,
			Angle2d.fromDegrees(0),
			0.59,
			Angle2d.fromDegrees(7.5),
			0.65,
			Angle2d.fromDegrees(10),
			0.70,
			Angle2d.fromDegrees(18.5)
		)
	);

}
