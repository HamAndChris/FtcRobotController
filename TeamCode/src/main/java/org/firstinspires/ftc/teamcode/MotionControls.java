package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** Class to contain all the motion control calculations that might be shared between auton and telemetry modes */
public class MotionControls {
    Localization localization;
    Telemetry telemetry;

    public MotionControls(Localization localization, Telemetry telemetry){
        this.localization = localization;
        this.telemetry = telemetry;
    }

    /** Generate a drive command to maintain the desired odometry position. */
    public Chassis.DriveCommand holdPositionCommand(Pose2D startingPose)
    {
        // Calculate distance and heading to starting position:
        double xyErrorDistance = localization.distanceTo(startingPose);
        double xyErrorHeading = localization.directionTo(startingPose);
        double headingError = localization.diffFromHeadingDeg(startingPose.getHeading(AngleUnit.DEGREES));

        // Apply translation control loop:
        double xyEffort = xyErrorDistance * 25.4 * Calibration.LASER_DIST_GAIN_P;
        xyEffort = applyLimit(xyEffort, Calibration.LASER_DIST_MAXPOWER); // Limit to max command

        // Convert XY translation effort to forward/right commands:
        localization.convertSpeedDirection(xyEffort, xyErrorHeading);
        double forward = localization.newForward;
        double right = localization.newRight;

        // Apply rotation control loop:
        double rotate = headingError * -Calibration.LASER_ANGLE_GAIN_P;
        rotate = applyLimit(rotate, Calibration.LASER_ANGLE_MAXPOWER); // Limit to max command

        telemetry.addData("holdPositionCommand", "%.2f / %.2f / %.2f", forward, right, rotate);
        return new Chassis.DriveCommand(forward, right, rotate);
    }

    /** Apply a symmetrical magnitude-only limit */
    double applyLimit(double desired, double maxMagnitude){
        return Math.max( Math.min(desired, maxMagnitude), -maxMagnitude );
    }
}
