package org.firstinspires.ftc.teamcode;
// File: Calibration.java

/**
 * Central place for all calibration constants.
 * These values can be used across multiple OpModes and classes.
 *
 * Note: If you change these and it fails to compile, it's because the ranges are being checked by a unit test
 *       which is located at TeamCode/src/test/java/org/firstinspires/ftc/teamcode/CalibrationTest.java
 */
public final class Calibration
{
    //=============================== Hardware Change Switches ===================================//
    public static final boolean DISABLE_I2C_DISTANCE_SENSORS = true;
    public static final boolean SINGLE_GAMEPAD_MODE          = false;
    public static final boolean USE_FIELD_RELATIVE           = false;
    public static final boolean PARKING_USE_LASERS           = false;
    public static final boolean APRIL_TAG_POWER_SAVING       = false; // Disable April tag processing when we're not using it to save CPU cycles

    //============================= Frequently Used Calibrations =================================//
    public static final double  TELEOP_POWER_LEVEL  = 1.0; // 1.0 = full speed
    public static final int     FLOWER_DRAIN_CYCLES = 1; // Number of times to move forward and back while draining flowers

    //========================= Camera Exposure / Gain Calibrations ==============================//
    public static final boolean CAMERA_AUTO_EXPOSURE = true; // For manual exposure, use AprilTagOptimizeExposure OpMode to tune values below
    public static final int     CAMERA_EXPOSURE_MS   = 4;     // Recommended range: 4 to 8 ms
    public static final int     CAMERA_GAIN          = 35;    // Recommended range: 20 to 50

    //============================ April Tag Aimbot Calibrations =================================//
    public static final double APRIL_TARGET_DISTANCE = 36.0;   // Adjust this to make the robot aim closer/farther from the hive
    public static final double APRIL_TARGET_BEARING  = 2.0;    // Adjust this to make robot aim to the left/right (higher = more left)
    public static final double APRIL_TARGET_YAW      = 0.0;    // Adjust this to offset robot position relative to hive (higher = more left)
    public static final double APRIL_DIST_GAIN_P     = 0.06;   // MotorSpeed/Inch: Forward control loop
    public static final double APRIL_YAW_GAIN_P      = 0.02;   // MotorSpeed/Deg: Strafing control loop
    public static final double APRIL_BEARING_GAIN_P  = 0.05;   // MotorSpeed/Deg: Rotation control loop
    public static final double APRIL_MAX_FORWARD     = 0.8;    // MotorSpeed: Maximum forward/backward command from alignment
    public static final double APRIL_MAX_RIGHT       = 0.8;    // MotorSpeed: Maximum right/left command from alignment
    public static final double APRIL_MAX_ROTATE      = 0.8;    // MotorSpeed: Maximum rotate command from alignment
    public static final double APRIL_FXFY_CORRECTION = 1.0;    // Ratio: Correction factor for camera calibration to fix detection distance
    public static final double APRIL_CAMERA_INCLINE  = 38;     // Degrees: How far below vertical camera is aimed (inclinometer on face of camera body)
    public static final double APRIL_CAMERA_HEIGHT   = 12.125;// Inches: Height of camera lens above ground
    public static final double APRIL_CAMERA_POS_Y    = 8.5;   // Inches: Y distance (fwd/back) from robot center to camera lens
    public static final double APRIL_CAMERA_POS_X    = 3.9;   // Inches: X distance (right/left) from robot center to camera lens
    public static final double APRIL_POSE_CONFIDENCE = 0.25;  // Filter Ratio: How strongly to update the robot location from tags (1.0 for instant, 0.0 for none)
    public static final double APRIL_HIVE_MIN_HEIGHT = 53;    // Inches: How high the hive opening center must be to consider it "tipped up"

    //========================== Autonomous Behavior Calibrations ================================//
    /** Seconds: Stop all movement after this amount of time to avoid penalties */
    public static final double AUTON_TIME_LIMIT   = 30;
    /** Inches: How far to come off wall before beginning to look for APRIL tags */
    public static final double AUTON_DIST_STEP1   = 9;
    /** Inches: Distance threshold when checking for parking spot openings */
    public static final double AUTON_PARKING_DISTANCE_THRESH = 20;
    /** Inches: Distance from center of robot to wall when strafing */
    public static final double AUTON_STRAFE_DIST  = 16;
    /** Inches: Distance from center of robot to wall to approach flowers */
    public static final double AUTON_FLOWER_DIST_APPROACH = 24;
    /** Inches: Travel distance to drain flowers (subtract from FLOWER_APPROACH to get distance from wall) */
    public static final double AUTON_FLOWER_DIST_DRAIN = 12;
    /** Seconds: How long to hold with bar inside flower */
    public static final double AUTON_FLOWER_PAUSE_INNER = 1.0;
    /** Seconds: How long to hold with bar outside flower */
    public static final double AUTON_FLOWER_PAUSE_OUTER = 0.5;
    /** MotorSpeed: How much speed to apply when ramming into the flower */
    public static final double AUTON_FLOWER_RAM_SPEED = 0.5;
    /** True/false: Whether to always strafe to the center of the hive before firing */
    public static final boolean AUTON_SUPER_ALIGN = true;
    /** Seconds: How long to pause after alignment is achieved before firing  */
    public static final double AUTON_ALIGN_SETTLING_PAUSE = 0.5;

    // Autonomous motion profiling calibrations:

    /** MotorSpeed: Wall-strafing speed for strafeAlongWall() operations */
    public static final double AUTON_STRAFE_SPEED   = 0.8;
    /** MotorSpeed: Translation speed for autoSlideTo() operations */
    public static final double AUTON_SLIDE_SPEED    = 0.8;
    /** MotorSpeed: Rotational speed for autoRotateTo() operations */
    public static final double AUTON_ROTATE_SPEED   = 0.8;
    /** MotorSpeed: Translational speed for slower movements like autoAlignAndFire */
    public static final double AUTON_WALK_SPEED    = 0.3;
    /** MotorSpeed/sec: How quickly to ramp up pure rotational movements */
    public static final double AUTON_ROTATE_ACCEL   = 1.5;
    /** MotorSpeed/sec: How quickly to ramp down pure rotational movements */
    public static final double AUTON_ROTATE_DECEL   = 0.7;
    /** MotorSpeed/sec: How quickly to ramp up/down combined translational/rotational movements */
    public static final double AUTON_COMBINED_ACCEL  = 1.5;
    /** MotorSpeed/sec: How quickly to ramp up/down combined translational/rotational movements */
    public static final double AUTON_COMBINED_DECEL  = 0.7;
    /** Inches: Distance for translational movements to be considered "at target" */
    public static final double AUTON_DIST_THRESHOLD = 1.0;
    /** InchesPerSec: Speed for translational movements to be considered "stopped" */
    public static final double AUTON_STOPPED_THRESHOLD = 1.0;
    /** DegreesPerSec: Speed for rotational movements to be considered "stopped" */
    public static final double AUTON_STOPPED_ROTATING_THRESHOLD = 10;
    /** Deg: IMU angle alignment "done" angle threshold */
    public static final double AUTON_ANGLE_THRESH   = 4.0;
    /** Sec: IMU angle alignment "done" time threshold */
    public static final double AUTON_ANGLE_SETTLING = 0.25;
    /** MotorSpeed/Deg: IMU angle alignment proportional gain */
    public static final double AUTON_ANGLE_GAIN_P = 0.5/45;
    /** Speed/inch: Position holding proportional gain */
    public static final double AUTON_POSITION_GAIN_P = 0.05;

    // Winch control calibrations:
    /** Encoder Counts: How far to rotate to fire the catapult */
    public static final int    WINCH_LAUNCH_AMOUNT = 1500;
    /** Encoder Counts: How far it must rotate after launching before we allow intake to turn on.
     *  Note: 84 RPM GoBilda motor is 1,993.6 PPR, and geared 1:4 to the cam wheels, so 7,974.4 counts = 1 wheel rotation. */
    public static final int    WINCH_INTAKE_LOCKOUT = 5980; // About 3/4 wheel rotation
    /** Motor Power: Starting amount to hold winch down */
    public static final double WINCH_HOLDING_FEEDFORWARD = 0.15;
    /** MotorPower/Counts: Motor holding proportional gain */
    public static final double WINCH_HOLDING_GAIN_P = 0.001;
    /** Seconds: How long after launch commanded to prevent any motion */
    public static final double WINCH_FIRING_LOCKOUT = 0.5;
    /** MotorPower: How much reverse power to apply when operator presses B */
    public static final double WINCH_UNWIND_POWER = 1.0;

    // Laser distance sensor calibrations:
    public static final double LASER_DISTANCE_WIDTH_MM = 12.375 * 25.4;
    public static final double LASER_ANGLE_GAIN_P   = 1./200; // Laser angle alignment proportional gain
    public static final double LASER_ANGLE_MAXPOWER = 0.5;
    public static final double LASER_TARGET_DIST_MM = 22 * 25.4; // Target distance from center of robot to wall during strafing
    public static final double LASER_DIST_GAIN_P    = 1./500;    // MotorSpeed/mm: How much forward/right power to apply when holding laser position
    public static final double LASER_DIST_MAXPOWER  = 0.5;
    public static final double LASER_SAMPLE_RATE    = 5;         // How often to sample the side lasers in autonomous (Hz)

    // LED control values from documentation:
    public static final double LED_OFF    = 0.10;
    public static final double LED_RED    = 0.29;
    public static final double LED_YELLOW = 0.38;
    public static final double LED_GREEN  = 0.50;
    public static final double LED_BLUE   = 0.61;
    public static final double LED_PURPLE = 0.72;
    public static final double LED_WHITE  = 0.85;

    // LED control setting based on behavior:
//    public static final double LED_WINCH_UP      = LED_OFF;
//    public static final double LED_WINCH_READY   = LED_GREEN;
    public static final double LED_AIMING        = LED_YELLOW;
    public static final double LED_READY_TO_FIRE = LED_GREEN;

    // Flower Bar positions:
    public static final double FLOWER_BAR_UP = 0.35;
    public static final double FLOWER_BAR_DOWN = 0.85;


    // Calculate the COUNTS_PER_INCH for your specific drive train.
    public static final double WHEEL_DIAMETER_INCHES  = 4.094; // For figuring circumference
    public static final double COUNTS_PER_OUTPUT_REV  = 537.7; // From datasheet
    public static final double COUNTS_PER_INCH        = (COUNTS_PER_OUTPUT_REV)
                                                            / (WHEEL_DIAMETER_INCHES * 3.1415);
    public static final double MOTOR_MAX_SPEED_RPM    = 312; // From datasheet
    public static final double MAX_SPEED_INCHES_PER_S = (MOTOR_MAX_SPEED_RPM / 60)
                                                            * (WHEEL_DIAMETER_INCHES * 3.1415);

}

