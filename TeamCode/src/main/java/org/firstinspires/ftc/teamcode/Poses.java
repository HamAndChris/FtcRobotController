package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class Poses {
    /** Left flower position */
    public static final Pose2D LEFT_FLOWER = new Pose2D(DistanceUnit.INCH,
            Calibration.AUTON_FLOWER_DIST_APPROACH, 47.5,
            AngleUnit.DEGREES, 180);

    /** Right (driver) flower position */
    public static final Pose2D RIGHT_FLOWER = new Pose2D(DistanceUnit.INCH,
            94, Calibration.AUTON_FLOWER_DIST_APPROACH,
            AngleUnit.DEGREES, -90);

    /** Left ideal firing position */
    public static final Pose2D LEFT_FIRING = new Pose2D(DistanceUnit.INCH,
            24, 59,
            AngleUnit.DEGREES, 0);

    /** Right ideal firing position */
    public static final Pose2D RIGHT_FIRING = new Pose2D(DistanceUnit.INCH,
            120, 59,
            AngleUnit.DEGREES, 180);

    /** Left ideal firing position */
    public static final Pose2D RIGHT_HIVE_CHECK = new Pose2D(DistanceUnit.INCH,
            120, 32,
            AngleUnit.DEGREES, 135);

    /** Intermediate step for traveling from right side to left side */
    public static final Pose2D RIGHT_TO_LEFT_WAYPOINT = new Pose2D(DistanceUnit.INCH,
            36, 30,
            AngleUnit.DEGREES, 45);

    /** Garden approach position before intaking pollen */
    public static final Pose2D GARDEN_APPROACH = new Pose2D(DistanceUnit.INCH,
            130, 36,
            AngleUnit.DEGREES, -90);

    /** Position just outside parking area, toward the left (wall) side. Can be used to check for robots using distance sensors. */
    public static final Pose2D PARKING_APPROACH_LEFT = new Pose2D(DistanceUnit.INCH,
            20, 38,
            AngleUnit.DEGREES, 90);

    /** Position just outside parking area, toward the right (non-wall) side. Can be used to check for robots using distance sensors. */
    public static final Pose2D PARKING_APPROACH_RIGHT = new Pose2D(DistanceUnit.INCH,
            52, 38,
            AngleUnit.DEGREES, 90);

    /** Position just outside parking area, toward the left (wall) side. Can be used to check for robots using distance sensors. */
    public static final Pose2D PARKING_APPROACH_CENTER = new Pose2D(DistanceUnit.INCH,
            36, 38,
            AngleUnit.DEGREES, 90);
}
