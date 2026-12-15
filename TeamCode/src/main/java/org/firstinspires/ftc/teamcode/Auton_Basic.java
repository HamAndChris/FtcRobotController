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

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Dictionary;
import java.util.Hashtable;
import java.util.List;


/* This OpMode will be the basis for all other Autonomous OpModes.
 * 
 * We will initialize all the inputs and outputs, but then just drive forward three inches.
 * Other Autonomous modes can extend this class and override the "doAuton" function.
*/

@Autonomous(name="Basic", group="Robot")
public class Auton_Basic extends LinearOpMode {

    // Hardware objects:
    DcMotor         intakeMotor1;
    DcMotor         intakeMotor2;
    DcMotor         winchMotor;
    DigitalChannel  magnetSensor;
    Servo           ledIndicator = null;
    Servo           flowerBar = null;
    private List<LynxModule> allHubs;

    // Helper files:
    AprilSensing      aprilSensing;
    Distances         distances;
    Localization      localization;
    Chassis           chassis;
    MotionControls    motionControls;

    // Calibrations that can be changed by other auton modes:
    private double slideSpeed = Calibration.AUTON_SLIDE_SPEED;

    private double rotateSpeed = Calibration.AUTON_ROTATE_SPEED;

    // Winch state machine variables:
    enum CatapultState { IDLE, WINDING, DOWN, LAUNCHING }
    int           winchLaunchStart;
    CatapultState catapultState = CatapultState.WINDING; // Always start winding

    // Other variables:
    final ElapsedTime runtime = new ElapsedTime();
    Dictionary<HardwareDevice, Double> cachedMotorPowers = new Hashtable<>(); // For performance improvement
    private double lastLaunchCommand = 0;  // Timestamp used for launchCatapult()
    private double lastMisalignedTime = 0; // Timestamp used for rotateToIMUAngle()

    // FPS profiling:
    private final Deque<Double> timestamps = new ArrayDeque<>();
    private static final int FPS_SAMPLES = 3;

    // Team alliance color (now switchable during init):
    public String teamColor() {
        return redTeam ? "RED" : "BLUE";
    }
    private boolean redTeam = false, teamChosen = false;
    private static final String KEY_REDTEAM = "LastTeamRed";

    // Helper to stop all "auto loop" auton modes once time is up:
    boolean timesNotUp(){
        return runtime.seconds() < Calibration.AUTON_TIME_LIMIT;
    }

    /** Placement instructions to show on Driver Hub during initialization. Other auton modes should override this. */
    public String placementInstructions(){
        return( "On driver wall, just left of parking zone" );
    }

    /** Description to show on Driver Hub during initialization. Other auton modes should override this. */
    public String modeDescription(){
        return String.format("Moves forward %.1f inches, right %.1f inches", Calibration.AUTON_DIST_STEP1, SLIDE_RIGHT_DIST);
    }

    // Behavior for just this auton mode:
    private static final double SLIDE_RIGHT_DIST = 12;

    @Override
    public void runOpMode() {
        // 1. Retrieve all connected REV Hubs (Control Hub + Expansion Hub)
        allHubs = hardwareMap.getAll(LynxModule.class);
        // 2. Set every hub to MANUAL bulk caching mode
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Initialize the hardware devices:
        initializeDevices();

        /* ********** Keep the winch wound while we wait for user to press START ************ */

        // If we've already set the team color, allow user to confirm. Otherwise, encourage them to choose.
        Boolean prevRedTeam = (Boolean) blackboard.get(KEY_REDTEAM);
        if( prevRedTeam != null ){
            teamChosen = true;
            redTeam = prevRedTeam;
        }

        while( opModeInInit() ){
            beginLoop("Waiting for Start");
            //telemetry.addData("Description", modeDescription());
            telemetry.addLine();
            telemetry.addData("Placement", placementInstructions());
            telemetry.addLine();

            telemetry.addLine("*****************************************");
            telemetry.addLine("*   Select Team with Driver Gamepad");
            if (teamChosen) {
                telemetry.addData("*        Selected", teamColor());
            }
            telemetry.addLine("*");
            telemetry.addLine("*             ( X )                  ( B )");
            telemetry.addLine("*            BLUE                 RED");
            telemetry.addLine("*****************************************");

            if( teamChosen ){
                setLEDTeamColor();
            }
            else {
                // Blink LED while we wait for user to select a team color with the gamepad.
                double partial = runtime.seconds() % 0.8;
                setLED( (partial > 0.4) ? Calibration.LED_RED : Calibration.LED_BLUE );
            }

            // Accept driver gamepad input to select the color
            if (gamepad1.b) {
                // B button is red so it sets red team
                redTeam = true;
                teamChosen = true;
                blackboard.put(KEY_REDTEAM, true); // Save in case we forget to set it next time
            } else if (gamepad1.x) {
                // X button is blue so it sets blue team
                redTeam = false;
                teamChosen = true;
                blackboard.put(KEY_REDTEAM, false); // Save in case we forget to set it next time
            }
        }

        // Set the LED to team color, and update the April Sensing logic:
        setLEDTeamColor();
        aprilSensing.setTeamColor(teamColor());

        /* *********** Call doAuton, which will be overridden by other auton modes ********** */

        runtime.reset(); // Set runtime to zero for timing
        doAuton();

        /* ******************************* Wrap everything up.  ***************************** */

        // After all steps complete, make sure to stop and turn off the LED:
        shutdownDevices();

        telemetry.addData("Autonomy", "Complete");
        telemetry.update();
        sleep(1000);  // pause to display final telemetry message.
    }

    // Function that performs the desired autonomous tasks. Override this to create new autons
    // without repeating all the setup code.
    public void doAuton()
    {
        // Set starting pose 12 inches to the left of desired parking spot
        localization.setPose(Poses.PARKING_LEFTSIDE_X - SLIDE_RIGHT_DIST, 9, 90);

        // Step 1 move forward 6 inches, then right 12 inches
        autoDriveForward(Poses.PARKING_REAR_WALL_DIST, 0.2);
        autoDriveSideways(SLIDE_RIGHT_DIST, 0.2);
        
        // Step 2 hold there so we don't get pushed out of the box, but stop at 30 seconds to avoid penalties
        if( Calibration.PARKING_USE_LASERS ) {
            autoHoldWallPositionX(Poses.PARKING_REAR_WALL_DIST);
        }
        else {
            autoHoldPositionNoLasers();
        }

        // Done! Now runOpMode() will take over and disable drives and LED
    }

    /** Initialize the hardware mapped devices. Available for override by auton modes that extend this one. */
    public void initializeDevices() {
        magnetSensor = hardwareMap.get(DigitalChannel.class, "MagSensor");
        intakeMotor1 = hardwareMap.get(DcMotor.class, "IntakeMotor");
        intakeMotor2 = hardwareMap.get(DcMotor.class, "IntakeMotor2");
        winchMotor = hardwareMap.get(DcMotor.class, "WinchMotor");
        ledIndicator = hardwareMap.get(Servo.class, "Indicator");
        flowerBar    = hardwareMap.get(Servo.class, "FlowerBar");

        // We set the left motors in reverse which is needed for drive trains where the left
        // motors are opposite to the right ones.
        winchMotor.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor1.setDirection(DcMotor.Direction.REVERSE);
        intakeMotor2.setDirection(DcMotor.Direction.REVERSE);

        // Set the flower bar up when initializing auton
        flowerBarUp();

        // Make motors brake when stopping
        winchMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize the chassis motors
        chassis = new Chassis(hardwareMap, telemetry);

        // Initialize the distance sensing algorithm:
        distances = new Distances(hardwareMap, telemetry);

        // Initialize the IMU and localization algorithm:
        localization = new Localization(hardwareMap, telemetry);

        // Initialize the APRIL tag sensing / webcam
        aprilSensing = new AprilSensing(teamColor(), hardwareMap, telemetry, localization);

        // Initialize motion controls calculations
        motionControls = new MotionControls(localization, telemetry);
    }

    /** Return all the hardware devices to their "off" state. Available for override by auton modes that extend this one. */
    public void shutdownDevices() {
        chassis.drive(0, 0, 0);
        intakeOff();
        flowerBarUp();
        setLED(Calibration.LED_OFF);
    }

    // Record a call and report telemetry the calculated calls-per-second over the last few calls.
    // Make sure you always call this at the beginning of each loop in doAuton()
    void beginLoop(String label) {
        // Send the previously added telemetry lines:
        telemetry.update();

        // Clear cached hardware reads to speed up I/O access:
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        // Get current timestamp:
        double now = runtime.seconds();
        double fps = 0.0;
        timestamps.addLast(now);

        // Keep only the last maxSamples timestamps
        if (timestamps.size() > FPS_SAMPLES) {
            timestamps.removeFirst();
        }

        // Calculate FPS if there are enough samples
        if (timestamps.size() == FPS_SAMPLES) {
            // Calculate rate: (number of calls - 1) / time span
            double span = timestamps.getLast() - timestamps.getFirst();
            fps = span > 0 ? (timestamps.size() - 1) / span : 0.0;
        }

        // Add first lines of telemetry:
        telemetry.addData(label, "%s, %.2f s, %.1f FPS", teamColor(), now, fps);

        // Update the odometry and laser sensors here since we always want the moving averages running:
        distances.update();
        localization.update();

        // Also process the winch state machine since we always want to keep its control loop active:
        doWinchStatemachine(false, false);
    }

    // Helper function to set LED color
    void setLED(double color){
        if( ledIndicator != null ) {
            setPositionCached(ledIndicator, color);
        }
    }
    void setLEDTeamColor(){
        setLED( (teamColor().contains("BLUE")) ? Calibration.LED_BLUE : Calibration.LED_RED );
    }


    // Helper to rotate the robot to a desired angle (positive = RIGHT), while optionally strafing and driving.
    // Returns true when angle has been achieved.
    // NOTE: IMU reading wraps around at 180 degrees, so never exceed that and always call localization.resetYaw() beforehand
    boolean rotateToClockwiseAngle(double targetAngle, double right, double forward)
    {
        double currentAngle = localization.getClockwiseAngle();
        // Apply basic rotation control loop:
        double rotate = (targetAngle - currentAngle) * Calibration.AUTON_ANGLE_GAIN_P;
        rotate = Math.max(Math.min(rotate, Calibration.AUTON_ROTATE_SPEED), -Calibration.AUTON_ROTATE_SPEED); // Limit max command
        chassis.drive(forward, right, rotate);

        // Return true if the angle is within 2 degrees for 0.25 seconds:
        double now = runtime.seconds();
        if( Math.abs(targetAngle - currentAngle) > Calibration.AUTON_ANGLE_THRESH ){
            lastMisalignedTime = now;
        }
        return (now - lastMisalignedTime) >= Calibration.AUTON_ANGLE_SETTLING;
    }


    // Apply motor torques to follow the wall at the desired strafing speed
    void strafeAlongWall(double wallDist_inches, double rightSpeed)
    {
        // Apply rotation control loop:
        double rotate = distances.WallAngle_Deg * -Calibration.LASER_ANGLE_GAIN_P;
        rotate = Math.min(Math.max(rotate, -Calibration.LASER_ANGLE_MAXPOWER), Calibration.LASER_ANGLE_MAXPOWER); // Limit to maximum rotation command

        // Apply distance control loop:
        double forward = (wallDist_inches*25.4 - distances.WallDist_mm) * Calibration.LASER_DIST_GAIN_P;
        forward = Math.min(Math.max(forward, -Calibration.LASER_DIST_MAXPOWER), Calibration.LASER_DIST_MAXPOWER); // Limit to maximum forward command

        // Correct forward/right ratio to keep moving straight along wall:
        double newRight = rightSpeed * Math.cos(distances.WallAngle_Rads) - forward * Math.sin(distances.WallAngle_Rads);
        double newForward = forward * Math.cos(distances.WallAngle_Rads) + rightSpeed * Math.sin(distances.WallAngle_Rads);
        chassis.drive(newForward, newRight, rotate);
    }

    /** Auto loop to strafe along the driver wall until the left distance sensor detects we're the correct distance from the left wall */
    void autoStrafeAlongWallToDistance(double leftWallDist_inches){
        autoStrafeAlongWallToDistance(Calibration.AUTON_STRAFE_DIST, leftWallDist_inches);
    }

    /** Auto loop to strafe along the driver wall until the left distance sensor detects we're the correct distance from the left wall */
    void autoStrafeAlongWallToDistance(double rearWallDist_inches, double leftWallDist_inches){
        String label = String.format("autoStrafe to %.1f inches", leftWallDist_inches);
        double strafeSpeed_inchPerSec = Calibration.AUTON_STRAFE_SPEED * Calibration.MAX_SPEED_INCHES_PER_S;
        double accel_InchPerSec2      = Calibration.AUTON_COMBINED_ACCEL * Calibration.MAX_SPEED_INCHES_PER_S;
        double decel_InchPerSec2      = Calibration.AUTON_COMBINED_DECEL * Calibration.MAX_SPEED_INCHES_PER_S;

        // Since we're not using the I2C distance sensors anymore, we just need to hope the localization is up to date:
        double distance, currentSpeed = 0;
        double lastTime = runtime.seconds();

        do {
            beginLoop(label);
            if( Calibration.DISABLE_I2C_DISTANCE_SENSORS ){
                distance = localization.getX() - 9;
            } else {
                distance = distances.getLeft_inches();
            }
            double distanceToGo = leftWallDist_inches - distance;

            // Calculate timestep:
            double now = runtime.seconds();
            double dt = now - lastTime;
            lastTime = now;

            // Calculate max speed command for smooth _deceleration_ from this distance using kinematics equation:
            double speedToGo = Math.sqrt( 2 * decel_InchPerSec2 * Math.abs(distanceToGo) ) * Math.signum(distanceToGo);

            // Use rate limiter to apply smooth _acceleration_ and cap to desired travel speed
            currentSpeed = applyLimitsOneSided(speedToGo, currentSpeed, accel_InchPerSec2, strafeSpeed_inchPerSec, dt);
            strafeAlongWall(rearWallDist_inches, Localization.findRightCommand(currentSpeed));

        } while( opModeIsActive() && timesNotUp() && Math.abs(distance - leftWallDist_inches) > Calibration.AUTON_DIST_THRESHOLD );
    }

    // Apply motor torques to hold the desired distance from rear wall and left distance sensor
    void holdWallPositionX(double wallDist_inches, double xInches)
    {
        double x = localization.getX();
        double right = (xInches - x) * 25.4 * Calibration.LASER_DIST_GAIN_P;
        right = Math.max(Math.min(right, Calibration.LASER_DIST_MAXPOWER), -Calibration.LASER_DIST_MAXPOWER); // Limit to max left/right command

        telemetry.addData("holdPositionLeft", "targetX %.1f, X %.1f, right %.1f", xInches, x, right);
        strafeAlongWall(wallDist_inches, right);
    }

    // Use the AprilSensing class to detect and choose alignment commands, then apply them along with the LED color:
    void AlineToAprilTag() {
        AlineToAprilTag(0, 0, 0);
    }

    // Use the AprilSensing class to detect and choose alignment commands, then apply them along with the LED color:
    void AlineToAprilTag(DriveCommand driveCmd) {
        AlineToAprilTag(driveCmd.forward, driveCmd.right, driveCmd.rotate);
    }

    // Use the AprilSensing class to detect and choose alignment commands, then apply them along with the LED color:
    void AlineToAprilTag(double forward, double right, double rotate) {
        aprilSensing.performSensing(forward, right, rotate, Calibration.AUTON_SUPER_ALIGN);
        chassis.drive(  aprilSensing.Forward,
                        aprilSensing.Right,
                        aprilSensing.Rotate);
        if( aprilSensing.OnTarget ){
            setLED( Calibration.LED_READY_TO_FIRE );
        }
        else if( aprilSensing.Detected ){
            setLED( Calibration.LED_AIMING );
        }
        else {
            setLEDTeamColor();
        }
    }
    
    // Drive both intake motors (1.0 full intake, -1.0 full reverse)
    void setIntakeMotors(double speed){
        setPowerCached(intakeMotor1, speed);
        setPowerCached(intakeMotor2, speed);
    }

    /** Helper function to set Flower Bar to down position */
    void flowerBarDown(){
        setPositionCached(flowerBar, Calibration.FLOWER_BAR_DOWN);
    }
    /** Helper function to set Flower Bar to up position */
    void flowerBarUp(){
        setPositionCached(flowerBar, Calibration.FLOWER_BAR_UP);
    }
    /** Helper function to tell whether the flower bar is already down */
    boolean isFlowerBarDown(){
        // Get previous power value:
        Double prevPos = cachedMotorPowers.get(flowerBar);
        if( prevPos == null ){
            return false;
        }
        // Return true if the flower bar has previously been commanded down
        return Math.abs(prevPos - Calibration.FLOWER_BAR_DOWN) < 0.05;
    }

    /** Helper function to set intake motors on */
    void intakeOn(){
        setIntakeMotors(1.0);
    }
    /** Helper function to set intake motors off */
    void intakeOff(){
        setIntakeMotors(0.0);
    }
    /** Helper function to set intake motors in reverse */
    void setIntakeOut(){
        setIntakeMotors(-1.0);
    }

    /** Call this to trigger a catapult launch, but not wait for results */
    void launchCatapult(){
        // Always turn off the intake before firing
        intakeOff();
        // Manipulating the state directly. Only allow when in DOWN state.
        if( catapultState == CatapultState.DOWN ){
            catapultState = CatapultState.LAUNCHING;
            lastLaunchCommand = runtime.seconds();
        }
    }

    /** Return true if the catapult has not finished launching or timed out */
    boolean waitingForLaunch(){
        return catapultState == CatapultState.LAUNCHING && (runtime.seconds() - lastLaunchCommand) < Calibration.WINCH_FIRING_LOCKOUT;
    }
    
    // Simplified version of the teleop winch state machine; no unwinding, or recovery from IDLE
    void doWinchStatemachine(boolean fireCatapult, boolean goToIdle) {
        // Idle state:
        if( catapultState == CatapultState.IDLE ){
            // Turn motor off
            setPowerCached(winchMotor, 0);

            // No conditions to exit IDLE in autonomous mode :(
        }
        // Winding state
        else if( catapultState == CatapultState.WINDING ){
            // Turn motor on
            setPowerCached(winchMotor, 1);
            // Check conditions
            if( !magnetSensor.getState() ){
                catapultState = CatapultState.DOWN;
                winchLaunchStart = winchMotor.getCurrentPosition();
            }
            if( goToIdle ){
                catapultState = CatapultState.IDLE;
            }
        }
        // Down state
        else if( catapultState == CatapultState.DOWN ){
            // Apply holding torque to motor
            double winchPower = (winchMotor.getCurrentPosition()-winchLaunchStart)
                    * -Calibration.WINCH_HOLDING_GAIN_P + Calibration.WINCH_HOLDING_FEEDFORWARD;
            setPowerCached(winchMotor, winchPower);

            // Check conditions
            if( fireCatapult ){
                catapultState = CatapultState.LAUNCHING;
            }
            if( goToIdle ){
                catapultState = CatapultState.IDLE;
            }
        }
        // Launching state
        else if( catapultState == CatapultState.LAUNCHING ){
            // Turn motor on
            setPowerCached(winchMotor, 1);
            // Check conditions
            if( (winchMotor.getCurrentPosition() - winchLaunchStart) > Calibration.WINCH_LAUNCH_AMOUNT ){
                catapultState = CatapultState.WINDING; // Go back to winding unless canceled
            }
            if( goToIdle ){
                catapultState = CatapultState.IDLE;
            }
        }
        else {
            catapultState = CatapultState.IDLE;
        }

        //telemetry.addData("Winch State", catapultState.name());
    }

    // Helper function to speed up loop time
    void setPowerCached(DcMotor motor, double power){
        // Get previous power value:
        Double prevPower = cachedMotorPowers.get(motor);
        if( prevPower == null ){
            prevPower = 0.0;
        }
        // Only update motor power if it changed by more than 2%, or we're stopping:
        if( Math.abs(power - prevPower) > 0.02 || (power == 0.0 && prevPower != 0.0) ) {
            motor.setPower(power);
            cachedMotorPowers.put(motor, power);
        }
    }

    // Helper function to speed up loop time
    void setPositionCached(Servo servo, double pos){
        // Get previous power value:
        Double prevPos = cachedMotorPowers.get(servo);
        if( prevPos == null ){
            prevPos = 0.0;
        }
        // Only update position if it changed by more than 2%:
        if( Math.abs(pos - prevPos) > 0.02 ) {
            servo.setPosition(pos);
            cachedMotorPowers.put(servo, pos);
        }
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

    /** Apply a symmetrical magnitude-only limit */
    double applyLimit(double desired, double maxMagnitude){
        return Math.max( Math.min(desired, maxMagnitude), -maxMagnitude );
    }

    /** Apply a rate + magnitude limit. Rate limit applies in both directions. */
    double applyLimitsSymmetrical(double desired, double last, double rateLimit, double maxMagnitude, double dt){
        // Calculate max allowed increase based on rate limit and passage of time:
        double maxIncrease = dt * rateLimit;
        double result;

        // Allow only that much increase or decrease
        result = Math.max(Math.min(desired, last + maxIncrease), last - maxIncrease);
        return applyLimit(result, maxMagnitude);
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

    /** Auto loop to smoothly drive to a desired X/Y position in a straight line using odometry.
     - Assumes zero speed at beginning and end of operation.
     - Locks heading to current value during operation.
     - Keeps trying forever until within 1 inch of target. */
    void autoSlideTo(double xInches, double yInches)
    {
        double originalHeading = Math.toDegrees( localization.getHeadingDeg() );
        autoSlideTo(xInches, yInches, originalHeading);
    }

    /** Auto loop to smoothly slide over to the left wall flower's approach position.
     *  Moves in a straight line, ideally you are already nearby before calling.
     *  Also lowers flower bar as it's sliding. */
    void autoSlideToLeftFlower() {
        // First decide if we need to rotate before sliding:
        double targetHeading = 180;
        if( localization.diffFromHeadingDeg(targetHeading) > 10 ){
            autoRotateTo(targetHeading);
        }
        flowerBarDown();
        autoSlideTo(Calibration.AUTON_FLOWER_DIST_APPROACH, 47.5, targetHeading);
    }

    /** Auto loop to smoothly slide over to the driver wall flower's approach position.
     *  Moves in a straight line, ideally you are already nearby before calling.
     *  Also lowers flower bar as it's sliding. */
    void autoSlideToRightFlower() {
        // First decide if we need to rotate before sliding:
        double targetHeading = -90;
        if( localization.diffFromHeadingDeg(targetHeading) > 10 ){
            autoRotateTo(targetHeading);
        }
        flowerBarDown();
        autoSlideTo(94, Calibration.AUTON_FLOWER_DIST_APPROACH, targetHeading);
    }

    /** Auto loop to smoothly drive to a desired X/Y position in a straight line using odometry.
     - Assumes zero speed at beginning and end of operation.
     - Locks heading to given value during operation.
     - Keeps trying forever until within 1 inch of target. */
    void autoSlideTo(Pose2D pose){
        autoSlideTo(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
    }

    void autoSlideToAbout(Pose2D pose){
        autoSlideToAbout(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
    }

    /** Slide smoothly in a straight line to the target position using odometry.
     *  Rather than a distance threshold, this method just decelerates to a stop as soon as it's
     *  within the deceleration radius of the target.
     */
    void autoSlideToAbout(double xInches, double yInches, double headingDeg)
    {
        double currentSpeed3D = 0;
        double lastTime = runtime.seconds();
        double speed_inchPerSec   = slideSpeed * Calibration.MAX_SPEED_INCHES_PER_S;
        double rotSpeed_degPerSec = Localization.calculateRotationDegPerSec(rotateSpeed);
        double ratio_inchPerDeg   = speed_inchPerSec / rotSpeed_degPerSec;
        double accel_InchPerSec2  = Calibration.AUTON_COMBINED_ACCEL * Calibration.MAX_SPEED_INCHES_PER_S;
        double decel_InchPerSec2  = Calibration.AUTON_COMBINED_DECEL * Calibration.MAX_SPEED_INCHES_PER_S;
        String label = String.format("autoSlideToAbout(%.0f, %.0f, %.0f)", xInches, yInches, headingDeg);
        boolean decelerating = false;

        while( opModeIsActive() && timesNotUp()
                && (!decelerating || currentSpeed3D > Calibration.AUTON_STOPPED_THRESHOLD) ){
            beginLoop(label);

            // Calculate timestep:
            double now = runtime.seconds();
            double dt = now - lastTime;
            lastTime = now;

            // Calculate new distance and heading to target:
            double xyDistanceToGo = localization.distanceTo(xInches, yInches);
            double degreesToGo = localization.diffFromHeadingDeg(headingDeg);
            double distanceToGo3D = Math.hypot(xyDistanceToGo, degreesToGo*ratio_inchPerDeg);

            // Calculate max speed command for smooth _deceleration_ from this distance using kinematics equation:
            double decelSpeed_inchPerSec = Math.sqrt( 2 * decel_InchPerSec2 * distanceToGo3D );

            // Check whether we're in the deceleration radius (or ever were):
            decelerating = decelerating || (currentSpeed3D >= decelSpeed_inchPerSec);

            // Choose desired speed based on that:
            double speedToGo_inchPerSec = decelerating ? 0.0 : speed_inchPerSec;

            // Use rate limiter to apply smooth accel/decel and cap to desired travel speed
            currentSpeed3D = applyLimitsAsymmetrical(speedToGo_inchPerSec, currentSpeed3D, accel_InchPerSec2, decel_InchPerSec2, speed_inchPerSec, dt);

            // Turn speed and translation direction into forward/rotate:
            double xySpeed = distanceToGo3D > 0.01 ? (currentSpeed3D * xyDistanceToGo / distanceToGo3D) : 0;
            double headingToTranslateDeg = localization.directionTo(xInches, yInches);
            DriveCommand driveCmdInchDeg = localization.convertSpeedDirection(xySpeed, headingToTranslateDeg);

            // Convert Z axis back to rotation degrees/sec:
            double rotationInchPerSec = distanceToGo3D > 0.01 ? (currentSpeed3D * degreesToGo*ratio_inchPerDeg / distanceToGo3D) : 0;
            driveCmdInchDeg.rotate = rotationInchPerSec / ratio_inchPerDeg;

            // Convert from inches and degrees back to motor powers:
            DriveCommand driveCommand = Localization.convertFromInchesAndDegrees(driveCmdInchDeg);

            chassis.drive(driveCommand);
        }
        // Stop drive motors
        chassis.stop();
    }

    /** Slide smoothly in a straight line to the target position using odometry.
     *  While on the way, as soon as an April tag is detected begin aligning and fire.
     */
    boolean auto360NoScope(Pose2D pose)
    {
        return auto360NoScope(pose, 100);
    }


    /** Slide smoothly in a straight line to the target position using odometry.
     *  While on the way, as soon as an April tag is detected begin aligning and fire.
     */
    boolean auto360NoScope(Pose2D pose, double abortTime)
    {
        String label = String.format("auto360NoScope(%.1f, %.1f, %.0f)",
                pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH), pose.getHeading(AngleUnit.DEGREES));
        boolean fired = false;
        double now = runtime.seconds();
        double lastNotOnTarget = now;

        // Make sure April tag processing is enabled:
        aprilSensing.enableProcessing();

        // Set up a new movement in MotionControls:
        motionControls.initializePointToPointMovement();

        while( opModeIsActive() && timesNotUp() && (now < abortTime)
                && ((now - lastNotOnTarget) < Calibration.AUTON_ALIGN_SETTLING_PAUSE) ){
            beginLoop(label);

            // Drive calculations are now commonized in Motion Controls class:
            DriveCommand driveCommand = motionControls.getPointToPointCommand(pose, slideSpeed, rotateSpeed);

            telemetry.addData("Before Alignment: Fwd/Right/Rot", driveCommand);

            // Now that the 'desired' speeds have been computed, perform April sensing and let it override them when it finds the tag
            AlineToAprilTag(driveCommand);
            if( !aprilSensing.OnTarget ) {
                // Not aligned yet (or lost alignment). Reset settling timer:
                lastNotOnTarget = now;
            }
        }
        // Stop drive motors
        chassis.stop();

        // Disable April tag processing to save CPU when we're not using it:
        aprilSensing.disableProcessing();

        // If we did successfully align and reach settling time, fire the catapult:
        if( (now - lastNotOnTarget) >= Calibration.AUTON_ALIGN_SETTLING_PAUSE ){
            launchCatapult();
            fired = true;
        }

        setLEDTeamColor(); // Reset LED to team color after april alignment

        // Wait for catapult to finish launching (if it is)
        while( opModeIsActive() && waitingForLaunch() && timesNotUp() ) {
            beginLoop("auto360NoScope (Launching)");
        }

        return fired;
    }
//    /** Slide smoothly in a straight line to the target position using odometry.
//     *  While on the way, as soon as an April tag is detected begin aligning and fire.
//     */
//    boolean auto360NoScope(Pose2D pose, double abortTime)
//    {
//        double xInches = pose.getX(DistanceUnit.INCH);
//        double yInches = pose.getY(DistanceUnit.INCH);
//        double headingDeg = pose.getHeading(AngleUnit.DEGREES);
//        double currentSpeed3D = 0;
//        double lastTime = runtime.seconds();
//        double speed_inchPerSec   = slideSpeed * Calibration.MAX_SPEED_INCHES_PER_S;
//        double rotSpeed_degPerSec = Localization.calculateRotationDegPerSec(rotateSpeed);
//        double ratio_inchPerDeg   = speed_inchPerSec / rotSpeed_degPerSec;
//        double accel_InchPerSec2  = Calibration.AUTON_COMBINED_ACCEL * Calibration.MAX_SPEED_INCHES_PER_S;
//        double decel_InchPerSec2  = Calibration.AUTON_COMBINED_DECEL * Calibration.MAX_SPEED_INCHES_PER_S;
//        String label = String.format("auto360NoScope(%.0f, %.0f, %.0f)", xInches, yInches, headingDeg);
//        boolean decelerating = false, fired = false;
//        aprilSensing.enableProcessing();
//
//        while( opModeIsActive() && timesNotUp() && runtime.seconds() < abortTime ){
////                && (!decelerating || currentSpeed3D > Calibration.AUTON_STOPPED_THRESHOLD) ){
//            beginLoop(label);
//
//            // Calculate timestep:
//            double now = runtime.seconds();
//            double dt = now - lastTime;
//            lastTime = now;
//
//            // Calculate new distance and heading to target:
//            double xyDistanceToGo = localization.distanceTo(xInches, yInches);
//            double degreesToGo = localization.diffFromHeadingDeg(headingDeg);
//            double distanceToGo3D = Math.hypot(xyDistanceToGo, degreesToGo*ratio_inchPerDeg);
//
//            // Calculate max speed command for smooth _deceleration_ from this distance using kinematics equation:
//            double decelSpeed_inchPerSec = Math.sqrt( 2 * decel_InchPerSec2 * distanceToGo3D );
//
//            // Check whether we're in the deceleration radius (or ever were):
//            decelerating = decelerating || (currentSpeed3D >= decelSpeed_inchPerSec);
//
//            // Choose desired speed based on that:
//            double speedToGo_inchPerSec = decelerating ? 0.0 : speed_inchPerSec;
//
//            // Use rate limiter to apply smooth accel/decel and cap to desired travel speed
//            currentSpeed3D = applyLimitsAsymmetrical(speedToGo_inchPerSec, currentSpeed3D, accel_InchPerSec2, decel_InchPerSec2, speed_inchPerSec, dt);
//
//            // Turn speed and translation direction into forward/rotate:
//            double xySpeed = distanceToGo3D > 0.01 ? (currentSpeed3D * xyDistanceToGo / distanceToGo3D) : 0;
//            double headingToTranslateDeg = localization.directionTo(xInches, yInches);
//            DriveCommand driveCmdInchDeg = localization.convertSpeedDirection(xySpeed, headingToTranslateDeg);
//
//            // Convert Z axis back to rotation degrees/sec:
//            double rotationInchPerSec = distanceToGo3D > 0.01 ? (currentSpeed3D * degreesToGo*ratio_inchPerDeg / distanceToGo3D) : 0;
//            driveCmdInchDeg.rotate = rotationInchPerSec / ratio_inchPerDeg;
//
//            // Convert from inches and degrees back to motor powers:
//            DriveCommand driveCommand = Localization.convertFromInchesAndDegrees(driveCmdInchDeg);
//
//            telemetry.addData(" Starting Fwd/Right/Rot", driveCommand);
//
//            // Now that the 'desired' speeds have been computed, perform April sensing and let it override them when it finds the tag
//            AlineToAprilTag(driveCommand);
//            if( aprilSensing.OnTarget ){
//                // Successfully aligned to april tag. Fire away!
//                autoPause(Calibration.AUTON_ALIGN_SETTLING_PAUSE);
//                launchCatapult();
//                fired = true;
//
//                // Break out of loop
//                break;
//            }
//
//        }
//        // Stop drive motors
//        chassis.stop();
//
//        // Disable April tag processing to save CPU when we're not using it:
//        aprilSensing.disableProcessing();
//
//        setLEDTeamColor(); // Reset LED to team color after april alignment
//
//        // Wait for catapult to finish launching (if it is)
//        while( opModeIsActive() && waitingForLaunch() && timesNotUp() ) {
//            beginLoop("auto360NoScope (Launching)");
//        }
//
//        return fired;
//    }

    /** Drive directly forward (or back) at given speed for the desired distance, no rotate or forward command */
    void autoDriveForward(double forwardInches, double absSpeed)
    {
        Pose2D start = localization.getPose();
        String label = String.format("autoDriveForward(%.1f)", forwardInches);
        while( opModeIsActive() && timesNotUp() && localization.distanceTo(start) < Math.abs(forwardInches) ){
            beginLoop(label);
            double forward = absSpeed * Math.signum(forwardInches);
            chassis.drive(forward, 0, 0);
        }
        chassis.stop();
    }

    /** Drive directly right (or left) at given speed for the desired distance, no rotate or forward command */
    void autoDriveSideways(double rightInches, double absSpeed)
    {
        Pose2D start = localization.getPose();
        String label = String.format("autoDriveSideways(%.1f)", rightInches);
        while( opModeIsActive() && timesNotUp() && localization.distanceTo(start) < Math.abs(rightInches) ){
            beginLoop(label);
            double right = absSpeed * Math.signum(rightInches);
            chassis.drive(0, right, 0);
        }
        chassis.drive(0,0,0);
    }

    /** Change the translational speed for autoSlideToPosition moves (from the default value in Calibrations) */
    public void setSlideSpeed(double slideSpeed){
        this.slideSpeed = slideSpeed;
    }

    /** Set the translational speed for autoSlideToPosition moves back to the default value in Calibrations */
    public void resetSlideSpeed(){
        this.slideSpeed = Calibration.AUTON_SLIDE_SPEED;
    }

    /** Change the rotational speed for autoSlideToPosition moves (from the default value in Calibrations) */
    public void setRotateSpeed(double rotateSpeed) {
        this.rotateSpeed = rotateSpeed;
    }

    /** Set the rotational speed for autoSlideToPosition moves back to the default value in Calibrations */
    public void resetRotateSpeed() {
        this.rotateSpeed = Calibration.AUTON_ROTATE_SPEED;
    }

    /** Auto loop to smoothly drive to a desired X/Y position in a straight line using odometry.
     - Assumes zero speed at beginning and end of operation.
     - Performs a 3-dimensional straight line movement so rotation and position should arrive at the same time. */
    void autoSlideTo(double xInches, double yInches, double headingDeg)
    {
        double currentSpeed3D = 0;
        double lastTime = runtime.seconds();
        double xyDistanceToGo = localization.distanceTo(xInches, yInches);
        double degreesToGo = localization.diffFromHeadingDeg(headingDeg);
        double speed_inchPerSec   = slideSpeed * Calibration.MAX_SPEED_INCHES_PER_S;
        double rotSpeed_degPerSec = Localization.calculateRotationDegPerSec(rotateSpeed);
        double ratio_inchPerDeg = speed_inchPerSec / rotSpeed_degPerSec;
        double accel_InchPerSec2  = Calibration.AUTON_COMBINED_ACCEL * Calibration.MAX_SPEED_INCHES_PER_S;
        double decel_InchPerSec2  = Calibration.AUTON_COMBINED_DECEL * Calibration.MAX_SPEED_INCHES_PER_S;
        String label = String.format("autoSlideTo(%.0f, %.0f, %.0f)", xInches, yInches, headingDeg);

        while( opModeIsActive() && timesNotUp()
                && (xyDistanceToGo > Calibration.AUTON_DIST_THRESHOLD
                || Math.abs(degreesToGo) > Calibration.AUTON_ANGLE_THRESH) ){
            beginLoop(label);

            // Calculate timestep:
            double now = runtime.seconds();
            double dt = now - lastTime;
            lastTime = now;

            // Calculate new distance and heading to target:
            xyDistanceToGo = localization.distanceTo(xInches, yInches);
            degreesToGo = localization.diffFromHeadingDeg(headingDeg);
            double distanceToGo3D = Math.hypot(xyDistanceToGo, degreesToGo*ratio_inchPerDeg);

            // Calculate max speed command for smooth _deceleration_ from this distance using kinematics equation:
            double speedToGo3D_inchPerSec = Math.sqrt( 2 * decel_InchPerSec2 * distanceToGo3D );

            // Use rate limiter to apply smooth _acceleration_ and cap to desired travel speed
            currentSpeed3D = applyLimitsOneSided(speedToGo3D_inchPerSec, currentSpeed3D, accel_InchPerSec2, speed_inchPerSec, dt);

            // Turn speed and translation direction into forward/rotate:
            double xySpeed = distanceToGo3D > 0.01 ? (currentSpeed3D * xyDistanceToGo / distanceToGo3D) : 0;
            double headingToTranslateDeg = localization.directionTo(xInches, yInches);
            localization.convertSpeedDirection(xySpeed, headingToTranslateDeg);
            DriveCommand driveCmdInchDeg = localization.convertSpeedDirection(xySpeed, headingToTranslateDeg);

            // Convert Z axis back to rotation degrees/sec:
            double rotationInchPerSec = distanceToGo3D > 0.01 ? (currentSpeed3D * degreesToGo*ratio_inchPerDeg / distanceToGo3D) : 0;
            driveCmdInchDeg.rotate = rotationInchPerSec / ratio_inchPerDeg;

            // Convert from inches and degrees back to motor powers:
            DriveCommand driveCommand = Localization.convertFromInchesAndDegrees(driveCmdInchDeg);

            chassis.drive(driveCommand);
        }
        chassis.stop();
    }

    /** Auto sequence to drain a flower. Must be already lines up with robot center AUTON_DIST_FLOWER inches from the wall.
     *  Does not wait for flower bar to go down. Make sure you set it down before calling this!
     *  It does raise the flower bar afterwards though.
     *  Now leave the intake ON when done. */
    void autoDrainFlower()
    {
        //double heading = localization.getHeadingSnappedTo(90);
//        double heading = localization.getHeadingDeg();
//        double startX = localization.getX();
//        double startY = localization.getY();
//
//        double drainX = startX + Math.cos(Math.toRadians(heading)) * Calibration.AUTON_FLOWER_DIST_DRAIN;
//        double drainY = startY + Math.sin(Math.toRadians(heading)) * Calibration.AUTON_FLOWER_DIST_DRAIN;

        // Flower bar should already be down, but if not, wait for it now:
        if( !isFlowerBarDown() ) {
            flowerBarDown();
            autoPause(1);
        }
        // Turn on intake.
        intakeOn();

        // jam into flower and back up, repeat as necessary
        for( int i=0; i < Calibration.FLOWER_DRAIN_CYCLES; i++ ) {
            //autoSlideTo(drainX, drainY, heading);
            autoDriveForward(Calibration.AUTON_FLOWER_DIST_DRAIN, Calibration.AUTON_FLOWER_RAM_SPEED);
            autoPause(Calibration.AUTON_FLOWER_PAUSE_INNER);

            // EXPERIMENTAL: Shimmy left and right
//            chassis.drive(0,0,1.0);
//            autoPause(0.2);
//            chassis.drive(0,0,-1.0);
//            autoPause(0.2);
//            chassis.drive(0,0,0);
            autoPause(Calibration.AUTON_FLOWER_PAUSE_INNER);

            //autoSlideTo(startX, startY, heading);
            autoDriveForward(-Calibration.AUTON_FLOWER_DIST_DRAIN, Calibration.AUTON_FLOWER_RAM_SPEED);
            autoPause(Calibration.AUTON_FLOWER_PAUSE_OUTER);
        }

        // Raise bar, leave intake on
        flowerBarUp();
    }

    /** Auto loop to just wait for a set number of seconds */
    void autoPause(double pauseSeconds){
        double end = runtime.seconds() + pauseSeconds;
        while( opModeIsActive() && timesNotUp() && runtime.seconds() < end ) {
            beginLoop("autoPause");
        }
    }

    /** Slide to LEFT parking approach pose, then use distance sensors to choose which side of the parking zone and go there.
     *  Does not return until the 30-second auton timer expires. */
    void autoParkLeft() {
        autoPark(true);
    }

    /** Slide to RIGHT parking approach pose, then use distance sensors to choose which side of the parking zone and go there.
     *  Does not return until the 30-second auton timer expires. */
    void autoParkRight() {
        autoPark(false);
    }

    /** Slide to parking approach pose, then use distance sensors to choose which side of the parking zone and go there.
     *  Does not return until the 30-second auton timer expires. */
    void autoPark(boolean leftSideFirst)
    {
        telemetry.addData("autoPark", "%s", leftSideFirst ? "Left first" : "Right first");
        Pose2D firstApproach  = leftSideFirst ? Poses.PARKING_APPROACH_LEFT  : Poses.PARKING_APPROACH_RIGHT;
        Pose2D secondApproach = leftSideFirst ? Poses.PARKING_APPROACH_RIGHT : Poses.PARKING_APPROACH_LEFT;
        Pose2D firstParking   = leftSideFirst ? Poses.PARKING_LEFT  : Poses.PARKING_RIGHT;
        Pose2D secondParking  = leftSideFirst ? Poses.PARKING_RIGHT : Poses.PARKING_LEFT;

        // First slide over to a good spot to check distance sensors:
        autoSlideToAbout(firstApproach);

        // Compare the distance sensors to a threshold to decide if the spot is open:
        double dist1L = distances.getRearLeft_inches();
        double dist1R = distances.getRearRight_inches();
        double openThresh = Calibration.AUTON_PARKING_DISTANCE_THRESH;
        Pose2D parkingPose;

        if( dist1L > openThresh && dist1R > openThresh ){
            // This side is open, go ahead and slide into place
            parkingPose = firstParking;
        }
        else {
            // Something might be in the way. Slide over to the other side and check distances again:
            autoSlideToAbout(secondApproach);
            double dist2L = distances.getRearLeft_inches();
            double dist2R = distances.getRearRight_inches();
            if( dist2L > openThresh && dist2R > openThresh ){
                // This side is open, go ahead and slide into place
                parkingPose = secondParking;
            }
            else {
                // Both sides look occupied. Go with whichever one had _more_ space:
                if( (dist1L+dist1R) > (dist2L+dist2R) ){
                    // More space on first. Need to slide back over there before parking though.
                    autoSlideToAbout(firstApproach);
                    parkingPose = firstParking;
                }
                else {
                    // More space on this side. Already in place to slide into parking
                    parkingPose = secondParking;
                }
            }
        }

        // Slide to the desired final spot
        autoSlideToAbout(parkingPose);

        // Hold position with (or without) distance sensors
        if( Calibration.PARKING_USE_LASERS ) {
            autoHoldWallPositionX(Poses.PARKING_REAR_WALL_DIST);
        }
        else {
            autoHoldPositionNoLasers();
        }
    }

    /** Auto loop to smoothly rotate to a desired heading (CCW degrees field-relative).
     - Assumes zero rotation speed at beginning and end of operation.
     - Locks position current value during operation.
     - Keeps trying forever until within 1 degree of target for 0.25 sec. */
    void autoRotateTo(double newHeadingDeg)
    {
        double originalX = localization.getX();
        double originalY = localization.getY();

        double currentDegPerSec = 0;
        double now = runtime.seconds();
        double lastTime = now;
        double degreesToGoCCW = -localization.diffFromHeadingDeg(newHeadingDeg);
        double rotSpeed_degPerSec = Localization.calculateRotationDegPerSec(Calibration.AUTON_ROTATE_SPEED);
        double rotAccel_degPerSec2 = Localization.calculateRotationDegPerSec(Calibration.AUTON_ROTATE_ACCEL);
        String label = String.format("autoRotateTo(%.1f)", newHeadingDeg);

        while( opModeIsActive() && timesNotUp() && Math.abs(degreesToGoCCW) > Calibration.AUTON_ANGLE_THRESH ){
            beginLoop(label);

            // Calculate timestep:
            now = runtime.seconds();
            double dt = now - lastTime;
            lastTime = now;

            // Calculate new distance and heading to target:
            degreesToGoCCW = localization.diffFromHeadingDeg(newHeadingDeg);

            // Calculate max speed command for smooth _deceleration_ from this distance using kinematics equation:
            double degPerSec = Math.sqrt( 2 * rotAccel_degPerSec2 * Math.abs(degreesToGoCCW) ) * Math.signum(degreesToGoCCW) ;

            // Use rate limiter to apply smooth _acceleration_ and cap to desired travel speed
            currentDegPerSec = applyLimitsOneSided(degPerSec, currentDegPerSec, rotAccel_degPerSec2, rotSpeed_degPerSec, dt);

            // Convert from deg/sec to motor power:
            double rotate = Localization.findRotateCommand(Math.toRadians(currentDegPerSec));

            // Apply control loop to keep position constant:
            double pX = (originalX - localization.getX()) * Calibration.AUTON_POSITION_GAIN_P;
            double pY = (originalY - localization.getY()) * Calibration.AUTON_POSITION_GAIN_P;
            DriveCommand driveCmd = localization.convertFieldRelative(pY, pX, rotate);

            chassis.drive(driveCmd);
        }
        chassis.drive(0,0,0);
    }
    /** Auto loop to smoothly rotate to a desired heading (CCW degrees field-relative).
     - Assumes zero rotation speed at beginning and end of operation.
     - Locks position current value during operation.
     - Assumes you are starting from a standstill.
     - Stops trying once within decel range */
    void autoRotateToAbout(double newHeadingDeg)
    {
        double originalX = localization.getX();
        double originalY = localization.getY();

        double currentDegPerSec = 0;
        double now = runtime.seconds();
        double lastTime = now;
        double degreesToGoCCW;
        boolean decelerating = false;
        double rotSpeed_degPerSec = Localization.calculateRotationDegPerSec(Calibration.AUTON_ROTATE_SPEED);
        double rotAccel_degPerSec2 = Localization.calculateRotationDegPerSec(Calibration.AUTON_ROTATE_ACCEL);
        double rotDecel_degPerSec2 = Localization.calculateRotationDegPerSec(Calibration.AUTON_ROTATE_DECEL);
        String label = String.format("autoRotateToAbout(%.1f)", newHeadingDeg);

        while( opModeIsActive() && timesNotUp()
                && !( decelerating && Math.abs(localization.getOmegaDeg()) <= Calibration.AUTON_STOPPED_ROTATING_THRESHOLD) ){
            beginLoop(label);

            // Calculate timestep:
            now = runtime.seconds();
            double dt = now - lastTime;
            lastTime = now;

            // Calculate new distance and heading to target:
            degreesToGoCCW = localization.diffFromHeadingDeg(newHeadingDeg);

            // Decide whether we're in the deceleration zone using kinematics equation:
            double decelSpeed_degPerSec = Math.sqrt( 2 * rotAccel_degPerSec2 * Math.abs(degreesToGoCCW) );
            decelerating = decelerating || Math.abs(localization.getOmegaDeg()) >= decelSpeed_degPerSec;
            double degPerSec = decelerating ? 0 : rotSpeed_degPerSec * Math.signum(degreesToGoCCW);

            // Use rate limiter to apply smooth accel/decel and cap to desired travel speed
            currentDegPerSec = applyLimitsAsymmetrical(degPerSec, currentDegPerSec, rotAccel_degPerSec2, rotDecel_degPerSec2, rotSpeed_degPerSec, dt);

            // Convert from deg/sec to motor power:
            double rotate = Localization.findRotateCommand(Math.toRadians(currentDegPerSec));

            // Just ignore position drift:
            chassis.drive(0, 0, rotate);
        }
        chassis.drive(0,0,0);
    }

    /** Attempt to align to APRIL tag and fire the catapult. Returns true if fire happens before abort time. */
    public boolean autoAlignAndFire(double abortTime){
        return autoAlignAndFire(abortTime, 0);
    }

    /** Attempt to align to APRIL tag and fire the catapult. Returns true if fire happens before abort time. */
    public boolean autoAlignAndFireFromWall(double abortTime){
        return autoAlignAndFire(abortTime, Calibration.AUTON_DIST_STEP1);
    }

    /** Attempt to align to APRIL tag and fire the catapult. Returns true if fire happens before abort time. */
    public boolean autoAlignAndFire(double abortTime, double forwardWalk){
        boolean fired = false;
        String label = String.format("autoAlignAndFire(%.0f, %.0f)", abortTime, forwardWalk);
        double currentForward = 0;
        double lastTime = runtime.seconds();
        aprilSensing.enableProcessing();

        while( opModeIsActive() && timesNotUp() && runtime.seconds() < abortTime ) {
            beginLoop(label);
            // Calculate timestep:
            double now = runtime.seconds();
            double dt = now - lastTime;
            lastTime = now;

            // Drive forward the desired amount while we wait for alignment to occur
            boolean walking = (forwardWalk > 0) && (distances.WallDist_inches < forwardWalk);
            double forwardDesired = walking ? Calibration.AUTON_WALK_SPEED : 0;
            currentForward = applyLimitsAsymmetrical(forwardDesired, currentForward, Calibration.AUTON_COMBINED_ACCEL, Calibration.AUTON_COMBINED_DECEL, Calibration.AUTON_WALK_SPEED, dt);

            // The AprilSensing logic will override forward when it finds the tag.
            AlineToAprilTag(forwardDesired, 0, 0);
            if( aprilSensing.OnTarget ){
                // Successfully aligned to april tag. Fire away!
                autoPause(Calibration.AUTON_ALIGN_SETTLING_PAUSE);
                launchCatapult();
                fired = true;

                // Break out of loop
                break;
            }
        }
        // Stop motors:
        chassis.stop();

        // Disable April tag processing to save CPU when we're not using it:
        aprilSensing.disableProcessing();

        setLEDTeamColor(); // Reset LED to team color after april alignment

        // Wait for catapult to finish launching (if it is)
        while( opModeIsActive() && waitingForLaunch() && timesNotUp() && runtime.seconds() < abortTime + 2 ) {
            beginLoop("autoAlignAndFire (Launching)");
        }

        return fired;
    }

    /** Auto loop to hold the desired distance from a rear and left wall using distance sensors (or odometry).
     *  Stops at 30 seconds to prevent penalties. */
    public void autoHoldWallPositionX(double inchesRear) {
        autoHoldWallPositionX(inchesRear, localization.getX());
    }

    /** Auto loop to hold the desired distance from a rear and left wall using distance sensors (or odometry).
     *  Stops at 30 seconds to prevent penalties. */
    public void autoHoldWallPositionX(double inchesRear, double xInches)
    {
        String label = String.format("autoHoldWallPositionX, %.1f rear, %.1f x", inchesRear, xInches);
        while( opModeIsActive() && timesNotUp() ){
            beginLoop(label);
            holdWallPositionX(inchesRear, xInches);
        }
    }

    /** Auto loop to hold the current X/Y/Heading, resisting attempts to be pushed around. Uses odometry and IMU only.
     *  Stops at 30 seconds to prevent penalties. */
    public void autoHoldPositionNoLasers()
    {
        Pose2D startingPose = localization.getPose();
        String label = String.format("autoHoldPosition(%.1f, %.1f, %.1f)",
                startingPose.getX(DistanceUnit.INCH), startingPose.getY(DistanceUnit.INCH), startingPose.getHeading(AngleUnit.DEGREES));

        while( opModeIsActive() && timesNotUp() ){
            beginLoop(label);

            DriveCommand driveCommand = motionControls.holdPositionCommand(startingPose);
            chassis.drive(driveCommand);
        }
    }

    /** Loop to wait for the hive to tip up until a certain time.
     *
     * @param abortTime: OpMode time after which to return False if no hive was detected.
     */
    public boolean autoWaitForHiveTip(double abortTime)
    {
        while( opModeIsActive() && timesNotUp() && runtime.seconds() < abortTime ){
            beginLoop("autoWaitForHiveTip");
            if( checkIfHiveIsTippedUp() ){
                return true;
            }
        }
        // No hive detected before timeout expired :(
        return false;
    }

    /** Helper function to check the April sensor and return true if the hive is tipped up */
    public boolean checkIfHiveIsTippedUp(){
        aprilSensing.performSensing(0,0,0, false);
        return aprilSensing.Detected;
    }

}
