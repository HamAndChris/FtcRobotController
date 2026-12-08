package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Distances {
    // Settings:
    private static final int FILTER_SIZE = 2;
    private double[][] distanceSamples = new double[4][FILTER_SIZE];
    // State variables
    public double WallAngle_Deg = 0, WallAngle_Rads = 0;
    public double WallDist_mm = 0, WallDist_inches = 0;
    private static final double MAX_VOLTS = 3.3 * 800/1000;
    private static final double MAX_DISTANCE_MM = 1000.0;
    private static final double VALID_WALL_DISTANCE_MM = 9900.0; // Disabled by setting high
    public boolean WallAngleValid = false;
    private double imuAngleWhenLastValid = 0, wallAngleWhenLastValid = 0;
    private boolean lastWallAngleValid = false;
    private final AnalogInput laserAnalog1, laserAnalog2;
    private final DistanceSensor distanceLeft, distanceRight;
    private final Telemetry telemetry;

    // Private variables used for left/right distance sensing:
    private double leftDist_mm = 0, rightDist_mm = 0;
    private double rearLeft_mm, rearRight_mm;
    private double lastLeftSample = 0, lastRightSample = 0; // Timestamp when last sampled
    private final ElapsedTime runtime = new ElapsedTime();

    // Constructor:
    public Distances(HardwareMap hardwareMap, Telemetry telemetry)
    {
        laserAnalog1 = hardwareMap.get(AnalogInput.class, "LaserAnalog1");
        laserAnalog2 = hardwareMap.get(AnalogInput.class, "LaserAnalog2");
        if( Calibration.DISABLE_I2C_DISTANCE_SENSORS ) {
            distanceLeft = null;
            distanceRight = null;
        }
        else {
            distanceLeft = hardwareMap.get(DistanceSensor.class, "Distance1");
            distanceRight = hardwareMap.get(DistanceSensor.class, "Distance2");
        }
        this.telemetry = telemetry;
    }

    public double getRearLeft_inches() {
        return rearLeft_mm / 25.4;
    }

    public double getRearRight_inches() {
        return rearRight_mm / 25.4;
    }

    // Sample the right distance sensor, only if it's been long enough since the last sample.
    // This improves performance because I2C reads slow everything down.
    public double getRight_mm(double sampleRate_Hz)
    {
        if( Calibration.DISABLE_I2C_DISTANCE_SENSORS ){
            return 0;
        }
        double samplePeriod = 1.0/sampleRate_Hz;
        double now = runtime.seconds();
        if( now - lastRightSample >= samplePeriod ){
            lastRightSample = now;
            rightDist_mm = distanceRight.getDistance(DistanceUnit.MM);
            // Correct for wall angle:
            if( WallAngleValid ){
                rightDist_mm = rightDist_mm * Math.cos(WallAngle_Rads);
            }
        }
        telemetry.addData("Right Laser", "%.1f mm", rightDist_mm);
        return rightDist_mm;
    }

    // Sample the left distance sensor, only if it's been long enough since the last sample.
    // This improves performance because I2C reads slow everything down.
    public double getLeft_mm(double sampleRate_Hz)
    {
        if( Calibration.DISABLE_I2C_DISTANCE_SENSORS ){
            return 0;
        }
        double samplePeriod = 1.0/sampleRate_Hz;
        double now = runtime.seconds();
        if( now - lastLeftSample >= samplePeriod ){
            lastLeftSample = now;
            leftDist_mm = distanceLeft.getDistance(DistanceUnit.MM);
            // Correct for wall angle:
            if( WallAngleValid ){
                leftDist_mm = leftDist_mm * Math.cos(WallAngle_Rads);
            }
        }
        telemetry.addData("Left Laser", "%.1f mm", leftDist_mm);
        return leftDist_mm;
    }

    // Shortcuts to use calibration value for sample rate:
    public double getRight_mm(){
        return getRight_mm(Calibration.LASER_SAMPLE_RATE);
    }
    public double getLeft_mm(){
        return getLeft_mm(Calibration.LASER_SAMPLE_RATE);
    }
    public double getRight_inches(){
        return getRight_mm() / 25.4;
    }
    public double getLeft_inches(){
        return getLeft_mm() / 25.4;
    }

    // Process the rear sensors and calculate wall angle/distance.
    // (don't read side sensors unless requested since reading I2C is slow)
    public void update()
    {
        // Read sensor voltage (0.0–3.3V)
        double volts1 = laserAnalog1.getVoltage();
        double volts2 = laserAnalog2.getVoltage();

        // Convert voltage to distance in millimeters (linear mapping)
        rearLeft_mm = (volts1 / MAX_VOLTS) * MAX_DISTANCE_MM;
        rearRight_mm = (volts2 / MAX_VOLTS) * MAX_DISTANCE_MM;

        // Apply moving average filters.
        // First shift new readings into table:
        for( int i = 1; i < FILTER_SIZE; i ++ ){
            for( int j = 0; j < 2; j ++ ){
                distanceSamples[j][i] = distanceSamples[j][i-1];
            }
        }
        distanceSamples[0][0] = rearLeft_mm;
        distanceSamples[1][0] = rearRight_mm;

        // Then average top rows of table, and determine whether angle reading is valid:
        rearLeft_mm = 0;
        rearRight_mm = 0;
        WallAngleValid = true;
        for( int i = 0; i < FILTER_SIZE; i ++ ){
            rearLeft_mm += distanceSamples[0][i];
            rearRight_mm += distanceSamples[1][i];
            if( distanceSamples[0][i] > VALID_WALL_DISTANCE_MM || distanceSamples[1][i] > VALID_WALL_DISTANCE_MM ){
                WallAngleValid = false;
            }
        }
        rearLeft_mm /= FILTER_SIZE;
        rearRight_mm /= FILTER_SIZE;

        // Switch between IMU and angle sensors:
        //if(WallAngleValid){
            // Calculate angle based on TRIGONOMETRY!!!
            WallAngle_Rads = Math.atan((rearRight_mm-rearLeft_mm) / Calibration.LASER_DISTANCE_WIDTH_MM);
            WallAngle_Deg = WallAngle_Rads * 180 / 3.1415926535897932384626433;

            // Use trigonometry again to correct true wall distance from center of rear bumper (NOT center of robot)
            double hypotenuse = (rearLeft_mm + rearRight_mm)/2;
            WallDist_mm = hypotenuse * Math.abs(Math.cos(WallAngle_Rads));
            WallDist_inches = WallDist_mm / 25.4;

            wallAngleWhenLastValid = WallAngle_Deg;
//        }
//        else {
//            // Angle sensors not valid. Use IMU dead reckoning instead (angle only)
//            double currentIMU = Localization.getIMUAngle();
//            if( lastWallAngleValid ){
//                imuAngleWhenLastValid = currentIMU;
//            }
//            WallAngle_Deg = (currentIMU - imuAngleWhenLastValid) + wallAngleWhenLastValid;
//        }
        lastWallAngleValid = WallAngleValid;

        telemetry.addData("Rear Lasers", "%.1f, %.1f mm", rearLeft_mm, rearRight_mm);
        telemetry.addData("Wall", "%.1f inch, %.1f deg", WallDist_inches, WallAngle_Deg);
    }
}
