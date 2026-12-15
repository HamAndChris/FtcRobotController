package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/** Class to contain all the motion control calculations that might be shared between auton and telemetry modes */
public class MotionControls {
    final Localization localization;
    final Telemetry telemetry;
    final ElapsedTime runtime = new ElapsedTime();

    // Motion pre-calculations:
    private double accel_InchPerSec2  = Calibration.AUTON_COMBINED_ACCEL * Calibration.MAX_SPEED_INCHES_PER_S;
    private double decel_InchPerSec2  = Calibration.AUTON_COMBINED_DECEL * Calibration.MAX_SPEED_INCHES_PER_S;

    // Motion states:
    private double  currentSpeed3D = 0.0;
    private boolean currentlyDecelerating = false;
    private double  lastTime = 0.0;

    public MotionControls(Localization localization, Telemetry telemetry){
        this.localization = localization;
        this.telemetry = telemetry;
    }

    /** Generate a drive command to maintain the desired odometry position. */
    public DriveCommand holdPositionCommand(Pose2D startingPose)
    {
        // Calculate distance and heading to starting position:
        double xyErrorDistance = localization.distanceTo(startingPose);
        double xyErrorHeading = localization.directionTo(startingPose);
        double headingError = localization.diffFromHeadingDeg(startingPose.getHeading(AngleUnit.DEGREES));

        // Apply translation control loop:
        double xyEffort = xyErrorDistance * 25.4 * Calibration.LASER_DIST_GAIN_P;
        xyEffort = applyLimit(xyEffort, Calibration.LASER_DIST_MAXPOWER); // Limit to max command

        // Convert XY translation effort to forward/right commands:
        DriveCommand driveCmd = localization.convertSpeedDirection(xyEffort, xyErrorHeading);

        // Apply rotation control loop, and limit to max power:
        driveCmd.rotate = applyLimit(headingError * -Calibration.LASER_ANGLE_GAIN_P, Calibration.LASER_ANGLE_MAXPOWER);

        telemetry.addData("holdPositionCommand", driveCmd);
        return driveCmd;
    }

    /** Set up the constants and state variables for a point-to-point 3D movement */
    public void initializePointToPointMovement() {
        currentSpeed3D = 0.0;
        currentlyDecelerating = false;
        lastTime = runtime.seconds();
    }

    /** Calculate the current drive command to accomplish the currently running point-to-point 3D movement */
    public DriveCommand getPointToPointCommand(Pose2D targetPose, double slideSpeed, double rotateSpeed)
    {
        // Convert speeds from 0.0-1.0 to inches and degrees:
        double speed_inchPerSec  = slideSpeed * Calibration.MAX_SPEED_INCHES_PER_S;
        double rotSpeed_degPerSec = Localization.calculateRotationDegPerSec(rotateSpeed);
        double ratio_inchPerDeg   = speed_inchPerSec / rotSpeed_degPerSec;

        // Calculate timestep:
        double now = runtime.seconds();
        double dt = now - lastTime;
        lastTime = now;

        // Calculate new distance and heading to target:
        double xyDistanceToGo = localization.distanceTo(targetPose);
        double degreesToGo = localization.diffFromHeadingDeg(targetPose);
        double distanceToGo3D = Math.hypot(xyDistanceToGo, degreesToGo*ratio_inchPerDeg);

        // Calculate max speed command for smooth _deceleration_ from this distance using kinematics equation:
        double decelSpeed_inchPerSec = Math.sqrt( 2 * decel_InchPerSec2 * distanceToGo3D );

        // Check whether we're in the deceleration radius (or ever were):
        currentlyDecelerating = currentlyDecelerating || (currentSpeed3D >= decelSpeed_inchPerSec);

        // Choose desired speed based on that:
        double speedToGo_inchPerSec = currentlyDecelerating ? 0.0 : speed_inchPerSec;

        // Use rate limiter to apply smooth accel/decel and cap to desired travel speed
        currentSpeed3D = applyLimitsAsymmetrical(speedToGo_inchPerSec, currentSpeed3D, accel_InchPerSec2, decel_InchPerSec2, speed_inchPerSec, dt);

        // Turn speed and translation direction into forward/rotate:
        double xySpeed = distanceToGo3D > 0.01 ? (currentSpeed3D * xyDistanceToGo / distanceToGo3D) : 0;
        double headingToTranslateDeg = localization.directionTo(targetPose);
        DriveCommand driveCmdInchDeg = localization.convertSpeedDirection(xySpeed, headingToTranslateDeg);

        // Convert Z axis back to rotation degrees/sec:
        double rotationInchPerSec = distanceToGo3D > 0.01 ? (currentSpeed3D * degreesToGo*ratio_inchPerDeg / distanceToGo3D) : 0;
        driveCmdInchDeg.rotate = rotationInchPerSec / ratio_inchPerDeg;

        // Convert from inches and degrees back to motor powers:
        return Localization.convertFromInchesAndDegrees(driveCmdInchDeg);
    }

    /** Apply a symmetrical magnitude-only limit */
    double applyLimit(double desired, double maxMagnitude){
        return Math.max( Math.min(desired, maxMagnitude), -maxMagnitude );
    }

    /** Apply a rate + magnitude limit. Rate limit applies in both directions with separate accel/decel. */
    double applyLimitsAsymmetrical(double desired, double last, double rateLimitIncreasing, double rateLimitDecreasing, double maxMagnitude, double dt){
        // Calculate max allowed increase based on rate limit and passage of time:
        double maxIncrease = dt * rateLimitIncreasing;
        double maxDecrease = dt * rateLimitDecreasing;
        double result;

        // Allow only that much increase or decrease
        if( last == 0 ){
            result = Math.max(Math.min(desired, maxIncrease), -maxIncrease);
        }
        else if( last > 0 ){
            result = Math.max(Math.min(desired, last + maxIncrease), last - maxDecrease);
        }
        else {
            result = Math.min(Math.max(desired, last - maxIncrease), last + maxDecrease);
        }
        return applyLimit(result, maxMagnitude);
    }
}
