package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class Poses {
    /** Left flower position */
    public static final Pose2D LEFT_FLOWER = new Pose2D(DistanceUnit.INCH,
            Calibration.AUTON_FLOWER_DIST_APPROACH, 48.5,
            AngleUnit.DEGREES, 180);

    /** Right (driver) flower position */
    public static final Pose2D RIGHT_FLOWER = new Pose2D(DistanceUnit.INCH,
            95.5, Calibration.AUTON_FLOWER_DIST_APPROACH,
            AngleUnit.DEGREES, -90);

    /** Left ideal firing position */
    public static final Pose2D LEFT_FIRING = new Pose2D(DistanceUnit.INCH,
            24, 59,
            AngleUnit.DEGREES, 0);

    /** Right ideal firing position */
    public static final Pose2D RIGHT_FIRING = new Pose2D(DistanceUnit.INCH,
            120, 59,
            AngleUnit.DEGREES, 180);

    /** Right hive checking position */
    public static final Pose2D RIGHT_HIVE_CHECK = new Pose2D(DistanceUnit.INCH,
            120, 30,
            AngleUnit.DEGREES, 135);

    /** Safe position to travel between left and right side of the field going underneat the hives */
    public static final Pose2D LEFT_UNDER_HIVE = new Pose2D(DistanceUnit.INCH,
            36, 62,
            AngleUnit.DEGREES, 90);

    /** Safe position to travel between left and right side of the field going underneat the hives */
    public static final Pose2D RIGHT_UNDER_HIVE = new Pose2D(DistanceUnit.INCH,
            12*9, 62,
            AngleUnit.DEGREES, 90);

    /** Intermediate step for traveling from right side to left side */
    public static final Pose2D LEFT_HIVE_CHECK = new Pose2D(DistanceUnit.INCH,
            36, 30,
            AngleUnit.DEGREES, 45);

    /** Garden approach position before intaking pollen */
    public static final Pose2D GARDEN_APPROACH = new Pose2D(DistanceUnit.INCH,
            130, 36,
            AngleUnit.DEGREES, -90);

    /** Inches: Distance from rear (driver) wall when parked */
    public static final double PARKING_REAR_WALL_DIST = 9.0;
    /** Inches: Final Y position to achieve parking rear wall distance */
    public static final double PARKING_Y = PARKING_REAR_WALL_DIST + 8;
    /** Inches: Y position to approach the parking zone and check for openings with the distance sensors */
    public static final double PARKING_APPROACH_Y = 38;
    /** Inches: Final X position when parking on LEFT side of the parking zone */
    public static final double PARKING_LEFTSIDE_X = 24;
    /** Inches: Final X position when parking on RIGHT side of the parking zone */
    public static final double PARKING_RIGHTSIDE_X = 48;
    /** Inches: How much to bias towards the center of parking zone when inspecting with distance sensors */
    public static final double PARKING_APPROACH_INSET_X = 6;

    /** Final parking position for the LEFT side of the parking zone */
    public static final Pose2D PARKING_LEFT = new Pose2D(DistanceUnit.INCH,
            PARKING_LEFTSIDE_X, PARKING_Y,
            AngleUnit.DEGREES, 90);

    /** Final parking position for the LEFT side of the parking zone */
    public static final Pose2D PARKING_RIGHT = new Pose2D(DistanceUnit.INCH,
            PARKING_RIGHTSIDE_X, PARKING_Y,
            AngleUnit.DEGREES, 90);

    /** Position just outside parking area, toward the left (wall) side. Can be used to check for robots using distance sensors. */
    public static final Pose2D PARKING_APPROACH_LEFT = new Pose2D(DistanceUnit.INCH,
            PARKING_LEFTSIDE_X + PARKING_APPROACH_INSET_X, PARKING_APPROACH_Y,
            AngleUnit.DEGREES, 90);

    /** Position just outside parking area, toward the right (non-wall) side. Can be used to check for robots using distance sensors. */
    public static final Pose2D PARKING_APPROACH_RIGHT = new Pose2D(DistanceUnit.INCH,
            PARKING_RIGHTSIDE_X - PARKING_APPROACH_INSET_X, PARKING_APPROACH_Y,
            AngleUnit.DEGREES, 90);
}
