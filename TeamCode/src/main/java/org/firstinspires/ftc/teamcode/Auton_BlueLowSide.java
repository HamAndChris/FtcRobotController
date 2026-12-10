/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.Dictionary;
import java.util.Hashtable;

@Autonomous(name="Blue Low Side", group="Robot")
public class Auton_BlueLowSide extends LinearOpMode {

    // Tuning multipliers. Mecanum wheels slip, especially when strafing.
    // Drive 100" and multiply by (100 / measured). Do the same for a 100" strafe.
    public static final double FORWARD_MULTIPLIER = 1.005;
    public static final double STRAFE_MULTIPLIER  = 0.92;
    public static final double ROTATE_MULTIPLIER  = 0.903; // Will need to recalibrate if width/length is changed

    // Some geometry:
    public static final double TRACKWIDTH_INCH  = 16; // Wheel center to wheel center, left-to-right
    public static final double TRACKLENGTH_INCH = 16; // Wheel center to wheel center, front-to-back

    // Behavior constants:
    public static final double DRIVE_SPEED = 0.7;

    // Helper files:
    Chassis chassis;
    Weapons weapons;

    // Hardware devices:
    IMU imu;

    // Other stuff:
    final ElapsedTime runtime = new ElapsedTime();
    Dictionary<HardwareDevice, Double> cachedMotorPowers = new Hashtable<>(); // For performance improvement

    @Override
    public void runOpMode() {
        // Initialize hardware devices
        imu = hardwareMap.get(IMU.class, "imu");

        // Initialize the chassis motors and effectors
        chassis = new Chassis(hardwareMap, telemetry);
        weapons = new Weapons(hardwareMap, telemetry);

        // Wait for start button
        telemetry.addLine("Waiting for Start");
        telemetry.update();
        waitForStart();

        /* *********** Call doAuton, which can be overridden by auton modes that extend this one ********** */

        runtime.reset(); // Set runtime to zero for timing
        doAuton();


        /* **************************** Wrap everything up.  ************************** */

        // After all steps complete, make sure to stop and turn off the LED:
        chassis.drive(0, 0, 0);

        telemetry.addData("Autonomy", "Complete");
        telemetry.update();
        sleep(1000);  // pause to display final telemetry message.
    }

    // Function that performs the desired autonomous script.
    public void doAuton() 
    {
        // Step 1 move forward a few inches
        driveInches(DRIVE_SPEED, 3, 3, 0, 0);

        // step 2 wait 10 seconds for partner to tip hive
        pauseSeconds(10);

        // step 3 shoot
        // TODO: Add shooting function

        // step 4 approach flower
        driveInches(DRIVE_SPEED, 4, 12, 0, 0);
        driveInches(DRIVE_SPEED, 4, 0, 12, 0);
        rotateDegreesClockwise(180);

        // step 5 drain flower
        driveInches(DRIVE_SPEED, 4, 10, 0, 0);
        // TODO: Add flower draining function
        driveInches(DRIVE_SPEED, 4, -10, 0, 0);

        // step 6 turn back around and drive back to shooting position
        rotateDegreesCounterClockwise(180);
        driveInches(DRIVE_SPEED, 4, 0, -12, 0);
        driveInches(DRIVE_SPEED, 4, -16, 0, 0); // Back up into wall a little to straighten out

        // step 7 shoot again
        // TODO: Add shooting function

        // step 8 park
        driveInches(DRIVE_SPEED, 4, 12, 0, 0);
        driveInches(DRIVE_SPEED, 4, 0, 50, 0);

        // Done! Now runOpMode() will take over and disable drives and LED
    }

    // Helper to stop all "auto loop" auton modes once time is up:
    boolean timesNotUp(){
        return runtime.seconds() < 30;
    }

    /** Auto loop to smoothly rotate a desired number of degrees couter-clockwise.
     - Keeps trying forever until within 1 degree of target */
    void rotateDegreesClockwise(double degreesToGoCW) {
        rotateDegreesCounterClockwise(-degreesToGoCW);
    }

    /** Auto loop to smoothly rotate a desired number of degrees couter-clockwise.
     - Keeps trying forever until within 1 degree of target */
    void rotateDegreesCounterClockwise(double degreesToGoCCW)
    {
        double startYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);  // CCW positive
        double targetYaw = AngleUnit.normalizeDegrees(startYaw + degreesToGoCCW);

        double limitedDegPerSec = 0;
        double now = runtime.seconds();
        double lastTime = now;
        double rotSpeed_degPerSec = 135; // TODO: Move this to calibration
        double rotAccel_degPerSec2 = 270; // TODO: Move this to calibration;
        String label = String.format("rotate(%.0f)", degreesToGoCCW);

        while( opModeIsActive() && timesNotUp() && Math.abs(degreesToGoCCW) > Calibration.AUTON_ANGLE_THRESH ){

            // Calculate timestep:
            now = runtime.seconds();
            double dt = now - lastTime;
            lastTime = now;

            // Calculate new distance and heading to target:
            double currentYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);  // CCW positive
            degreesToGoCCW = AngleUnit.normalizeDegrees(targetYaw - currentYaw);

            // Calculate max speed command for smooth _deceleration_ from this distance using kinematics equation:
            double degPerSec = Math.sqrt( 2 * rotAccel_degPerSec2 * Math.abs(degreesToGoCCW) ) * Math.signum(degreesToGoCCW) ;

            // Use rate limiter to apply smooth _acceleration_ and cap to desired travel speed
            limitedDegPerSec = applyLimitsOneSided(degPerSec, limitedDegPerSec, rotAccel_degPerSec2, rotSpeed_degPerSec, dt);

            // Convert from deg/sec to motor power:
            double rotate = findRotateCommand(Math.toRadians(limitedDegPerSec));
            chassis.drive(0, 0, rotate);

            telemetry.addData(label, "Time %.1f, DegToGo %.0f, Deg/s %.2f", now, degreesToGoCCW, rotate);
            telemetry.update();
        }
        chassis.drive(0,0,0);
    }

    /** Get the rotation command for a desired angular rate in CCW radians/s */
    public static double findRotateCommand(double radiansPerSec){
        double radius = Math.hypot(TRACKLENGTH_INCH/2, TRACKWIDTH_INCH/2);  // How far each wheel is from robot center
        double scrubRatio = TRACKWIDTH_INCH/2 / radius;                     // How much of the motor speed is actually applied to turning the robot
        double desiredWheelSpeed_inchPerSec = radiansPerSec * radius / scrubRatio;
        double desiredMotorSpeed = -desiredWheelSpeed_inchPerSec / Calibration.MAX_SPEED_INCHES_PER_S / ROTATE_MULTIPLIER;
        return Math.max(Math.min(desiredMotorSpeed, 1.0), -1.0);
    }

    /** Apply a rate + magnitude limit. Rate limit is only applied when moving away from zero. */
    double applyLimitsOneSided(double desired, double last, double rateLimit, double maxMagnitude, double dt){
        // Calculate max allowed increase based on rate limit and passage of time:
        double maxIncrease = dt * rateLimit;
        double result;

        // Allow only that much increase, but instant decrease back to zero:
        if( last >= 0 ){
            result = Math.max(Math.min(desired, last + maxIncrease), 0 - maxIncrease);
        } else {
            result = Math.min(Math.max(desired, last - maxIncrease), 0 + maxIncrease);
        }
        return Math.max(Math.min(result, maxMagnitude), -maxMagnitude);
    }

    /*
     *  Method to perform a relative move, based on encoder counts.
     *  Encoders are not reset as the move is based on the current position.
     *  Move will stop if any of three conditions occur:
     *  1) Move gets to the desired position
     *  2) Move runs out of time
     *  3) Driver stops the OpMode running.
     */
    public void driveInches(double speed, double timeoutS, double forward, double right, double rotate) {
        double start = runtime.seconds();

        // Ensure that the OpMode is still active
        if (opModeIsActive()) {
            // Kick off the move:
            chassis.startDrivePosition(speed, forward, right, rotate);


            // keep looping while we are still active, and there is time left, and both motors are running.
            // Note: We use (isBusy() && isBusy()) in the loop test, which means that when EITHER motor hits
            // its target position, the motion will stop.  This is "safer" in the event that the robot will
            // always end the motion as soon as possible.
            // However, if you require that BOTH motors have finished their moves before the robot continues
            // onto the next step, use (isBusy() || isBusy()) in the loop test.
            while (opModeIsActive() && (runtime.seconds()-start < timeoutS) && chassis.drivePositionBusy() ) {
                telemetry.addData("drivePosition", "fwd %.1f, right %.1f, rot %.1f", forward, right, rotate);
                telemetry.addData("Time", ".1f", runtime.seconds());
                telemetry.update();
            }
            // Allow settling time for encoder position
            sleep(250);

            // Stop the move and reset motors back to normal mode:
            chassis.stopDrivePosition();
        }
    }

    /** Auto loop to just wait for a set number of seconds */
    void pauseSeconds(double pauseSeconds){
        double end = runtime.seconds() + pauseSeconds;
        telemetry.addData("pauseSeconds", ".1f", pauseSeconds);
        telemetry.update();
        while( opModeIsActive() && runtime.seconds() < end ) {
            sleep(100);
        }
    }
}
