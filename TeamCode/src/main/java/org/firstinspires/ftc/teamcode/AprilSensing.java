package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;
import java.util.concurrent.TimeUnit;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class AprilSensing {
    private String TeamColor;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;
    private final Telemetry telemetry;
    private final Localization localization;

    public double Forward = 0, Rotate = 0, Right = 0; // Outputs after calling AlineToAprilTag()
    public boolean Detected = false, OnTarget = false; // Whether we found a tag and are in an acceptable firing position

    public static final boolean ALLOW_STRAFING_IN_ALIGNMENT = true;


    public AprilSensing(String teamColor, HardwareMap hardwareMap, Telemetry telemetry, Localization localization){
        TeamColor = teamColor;
        this.telemetry = telemetry;
        this.localization = localization;

        // Set camera orientation so we can use robotPose for localization.
        // See: https://ftc-docs.firstinspires.org/en/latest/apriltag/vision_portal/apriltag_localization/apriltag-localization.html

        // Measured 11/18/2026

        // Origin location: Center of the robot at field height
        // Axes orientation: +x right, +y forward, +z upward
        Position cameraPosition = new Position(DistanceUnit.INCH, Calibration.APRIL_CAMERA_POS_X, Calibration.APRIL_CAMERA_POS_Y, Calibration.APRIL_CAMERA_HEIGHT, 0);

        // If all values are zero (no rotation), that implies the camera is pointing straight up.
        // In most cases, you’ll need to set the pitch to -90 degrees (rotation about the x-axis),
        // meaning the camera is horizontal. Use a yaw of 0 if the camera is pointing forwards,
        // +90 degrees if it’s pointing straight left, -90 degrees for straight right, etc.
        // You can also set the roll to +/-90 degrees if it’s vertical, or 180 degrees if it’s upside-down.
        YawPitchRollAngles cameraOrientation = new YawPitchRollAngles(AngleUnit.DEGREES,
                0, - Calibration.APRIL_CAMERA_INCLINE, 0, 0);

        // Initialize camera:
        //aprilTag = AprilTagProcessor.easyCreateWithDefaults();


        // Allow instantiation with no hardware for unit testing
        if( hardwareMap == null ) {
            aprilTag = null;
            visionPortal = null;
        } else {
            // Adjust camera intrinsics provided by GoBilda to match observed measurements
            double fx = 908.758 * Calibration.APRIL_FXFY_CORRECTION;
            double fy = 908.758 * Calibration.APRIL_FXFY_CORRECTION;
            double cx = 696.345;
            double cy = 376.979;
            // Create the AprilTag processor.
            aprilTag = new AprilTagProcessor.Builder()
                    // The following default settings are available to un-comment and edit as needed.
                    //.setDrawAxes(true) // Changed in V12.0
                    //.setDrawTagOutline(true)
                    //.setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                    //.setTagLibrary(AprilTagGameDatabase.getCenterStageTagLibrary())
                    //.setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    //.setDrawCubeProjection(false)

                    // == CAMERA CALIBRATION ==
                    // If you do not manually specify calibration parameters, the SDK will attempt
                    // to load a predefined calibration for your camera.
                    .setLensIntrinsics(fx, fy, cx, cy)

                    // Set the camera location so we can use robotPose:
                    .setCameraPose(cameraPosition, cameraOrientation)

                    // Apply the custom field locations and orientations we determined with LINEAR ALGEBRA:
                    .setTagLibrary(CustomAprilTagGameDatabase.getCurrentGameTagLibrary())

                    .build();

            VisionPortal.Builder builder = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .setCameraResolution(new android.util.Size(1280, 800)) // match supported resolution
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(aprilTag);
            visionPortal = builder.build();

            // If we want manual exposure/gain, set it now:
            if( !Calibration.CAMERA_AUTO_EXPOSURE ){
                setManualExposure(Calibration.CAMERA_EXPOSURE_MS, Calibration.CAMERA_GAIN);
            }
        }
    }

    /** Switch teams */
    public void setTeamColor(String teamColor){
        TeamColor = teamColor;
    }

    /** Directly access the AprilTag processor's readings, for calibration or whatever */
    public List<AprilTagDetection> getDetectionsRaw(){
        return aprilTag.getDetections();
    }

    /** Read the April tags visible in the camera, and if there is a tipped-up hive in the correct color,
     *  calculate the proper Forward/Right/Rotate commands needed to align to it.
     * @param forward       Gamepad command to pass-through if no detection is found
     * @param right         Gamepad command to pass-through if no detection is found (or superAlign is false)
     * @param rotate        Gamepad command to pass-through if no detection is found
     * @param superAlign    If true, will strafe to right in front of the hive. False will just align angle/distance.
     */
    public DriveCommand performSensing(double forward, double right, double rotate, boolean superAlign) {
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        Detected = false;
        OnTarget = false;
        Rotate = rotate;
        Forward = forward;
        Right = right;

        // Step through the list of detections and display info for each one.
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                String name = clusterDet.metadata.name;
                // Determine age of reading:
                long currentNanoTime = System.nanoTime();
                long ageNanos = currentNanoTime - detection.frameAcquisitionNanoTime;
                double ageMillis = ageNanos / 1_000_000.0;

                // Find the hive that's the correct color, and tipped upwards (not upside down)
                if( name.contains(TeamColor) && hiveIsTippedUp(clusterDet) && ageMillis < 250.0 ){
                    Detected = true;
                    telemetry.addData("\n==== Tag Cluster", "%s, (%d %%)", name, clusterDet.percentClusterFound);
                    //telemetry.addData("XYZ", "%6.1f %6.1f %6.1f  (inch)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z);
                    telemetry.addData("PRY","%6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw);
                    telemetry.addData("RBE","%6.1f %6.1f %6.1f  (inch, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation);
                    Position pos = detection.robotPose.getPosition();
                    YawPitchRollAngles orx = detection.robotPose.getOrientation();
                    telemetry.addData("Robot","XYZ %.1f %.1f %.1f, RPY %.1f %.1f %.1f",
                            pos.x, pos.y, pos.z, orx.getRoll(), orx.getPitch(), orx.getYaw() + 90); // Reported reference frame is rotated 90 for some reason
                    // Debugging: also print hive field position
                    //telemetry.addData("Hive Pos","XYZ %s", clusterDet.metadata.fieldPosition);
                    //telemetry.addData("Hive Quat","%s", clusterDet.metadata.fieldOrientation);
                    telemetry.addData("Tag Height/Distance", "%.1f, %.1f inch", detectionHeight(clusterDet), detectionXYDistance(clusterDet));

                    // Apply the control loop to it! (this is a separate function now so it can be unit tested)
                    applyAlignmentControlLoop(clusterDet, right, superAlign);

                    // Update the robot's position estimate if we're not moving too much:
                    if( robotPoseValid(clusterDet) && Math.abs(Rotate) < 0.15 && Math.abs(Forward) < 0.15 && Math.abs(Right) < 0.15 ) {
                        // Note: Reported reference frame is rotated 90 for some reason
                        if( localization != null ) {
                            localization.setPoseFiltered(pos.x, pos.y, orx.getYaw() + 90, Calibration.APRIL_POSE_CONFIDENCE); // Use some light filtering
                            telemetry.addLine("Location Updated!");
                        } else {
                            telemetry.addLine("Location would have been updated!");
                        }
                    }

                    // Apply threshold to determine if we are on target enough to fire:
                    if( Math.abs(Rotate) < 0.05 && Math.abs(Forward) < 0.05 && Math.abs(Right) < 0.05 ){
                        OnTarget = true;
                        telemetry.addLine("On Target!");
                    }
                }
            }
        }   // end for() loop

        // Add "key" information to telemetry
//        telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
//        telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
//        telemetry.addLine("RBE = Range, Bearing & Elevation");
        return new DriveCommand(Forward, Right, Rotate);
    }

    /** Helper function to limit the maximum magnitude of an input. Annoying that there's no built-in. */
    private static double clip(double input, double maxMagnitude){
        return Math.max( Math.min(input,  maxMagnitude),  -maxMagnitude );
    }

    /** Enable the processing of April tags. Do this before alignment if it has been disabled to save CPU. */
    void enableProcessing(){
        visionPortal.setProcessorEnabled(aprilTag, true);
    }

    /** Disable the processing of April tags. Do this to save CPU, but remember to re-enable before aligning. */
    void disableProcessing(){
        if( Calibration.APRIL_TAG_POWER_SAVING ) {
            visionPortal.setProcessorEnabled(aprilTag, false);
        }
    }

    /** Apply alignment control loops to the detected tag cluster */
    DriveCommand applyAlignmentControlLoop(AprilTagClusterDetection clusterDet, double right, boolean superAlign)
    {
        // Rotation control loop:
        Rotate = (Calibration.APRIL_TARGET_BEARING - clusterDet.ftcPose.bearing)
                * Calibration.APRIL_BEARING_GAIN_P;
        Rotate = clip(Rotate, Calibration.APRIL_MAX_ROTATE);

        // Radial speed control loop (previously Forward only):
        double distXY = detectionXYDistance(clusterDet);
        double radial = (Calibration.APRIL_TARGET_DISTANCE - distXY)
                * -Calibration.APRIL_DIST_GAIN_P;
        radial = clip(radial, Calibration.APRIL_MAX_FORWARD);

        // Tangential control (either feedback loop, user input, or nothing):
        double tangential;//, extraRadsPerSec;
        if( superAlign ){
            // Tangential speed control loop:
            tangential = -(Calibration.APRIL_TARGET_YAW - trueYawPositionDeg(clusterDet))
                    * Calibration.APRIL_YAW_GAIN_P;

            // Use expected lateral velocity to calculate extra rotation rate needed to maintain target:
            //extraRadsPerSec = commandedAngularRateAboutTag(tangential, clusterDet);
        }
        else if( ALLOW_STRAFING_IN_ALIGNMENT  ) {
            // Allow strafing, with rotation added:
            tangential = -right;

            // Use actual lateral velocity to calculate extra rotation rate needed to maintain target:
            //extraRadsPerSec = actualAngularRateAboutTag(clusterDet);
        }
        else {
            // No strafing allowed.
            tangential = 0;
            //extraRadsPerSec = 0;
        }
        tangential = clip(tangential, Calibration.APRIL_MAX_RIGHT);

        // Mix tangential and radial control loops into forward/right commands:
        double bearing = trueBearing(clusterDet);
        Forward = radial * Math.cos(bearing) - tangential * Math.sin(bearing);
        Right   = radial * Math.sin(bearing) - tangential * Math.cos(bearing);

        // Use expected lateral velocity to calculate extra rotation rate needed to maintain target:
        double extraRadsPerSec = commandedAngularRateAboutTag(tangential, clusterDet);
        double extraRotate = Localization.findRotateCommand(extraRadsPerSec);
        Rotate += extraRotate;

        if( telemetry != null ) {
            telemetry.addData("Rad/Tang/ExtraRot", "%3.2f / %3.2f / %3.2f", radial, tangential, extraRotate);
            telemetry.addData("Forward/Right/Rotate", "%3.2f / %3.2f / %3.2f", Forward, Right, Rotate);
        }

        return new DriveCommand(Forward, Right, Rotate);
    }

    /** Determine whether it is safe to use this April tag cluster to update field position */
    boolean robotPoseValid(AprilTagClusterDetection cluster){
        // Need to make sure this hive is a good detection, the right color, tipped up, and not bogus
        Position pos = cluster.robotPose.getPosition();
        YawPitchRollAngles orx = cluster.robotPose.getOrientation();
        return cluster.percentClusterFound > 74   // At least 3 APRIL tags are detected
                && Math.abs(pos.z) < 8            // Valid robot pose (near the floor)
                && Math.abs(orx.getPitch()) < 5   // Valid robot pose (robot upright)
                && Math.abs(orx.getRoll()) < 5;   // Valid robot pose (robot upright)
    }

    /** Calculate the robot's translational speed orthogonal to the radius to the tag (inch/sec, CCW = positive) */
    double tangentialSpeedAboutTag(AprilTagClusterDetection det){
        // Use built-in pose estimation which includes the camera position on robot
        double headingDiff = trueBearing(det);

        double xVel = localization.getRobotVx();
        double yVel = localization.getRobotVy();
        return Math.sin(headingDiff) * xVel - Math.cos(headingDiff) * yVel;
    }

    /** Calculate actual angular rate of rotation around the tag cluster (in radians/sec CCW) */
    double actualAngularRateAboutTag(AprilTagClusterDetection det){
        double dist = detectionXYDistance(det);
        return (dist > 0.01) ? (tangentialSpeedAboutTag(det) / dist) : 0;
    }

    /** Calculate the expected rate of rotation around the tag cluster based on tangential command (in radians/sec CCW) */
    double commandedAngularRateAboutTag(double tangential, AprilTagClusterDetection det){
        double distInches = detectionXYDistance(det);
        double tangSpeedInchesPerSec = -tangential * Calibration.MAX_SPEED_INCHES_PER_S;
        return (distInches > 0.01) ? (tangSpeedInchesPerSec / distInches) : 0;
    }

    /** Calculate the height of the detection based on trigonometry */
    double detectionHeight(AprilTagDetection det){
        double elevation = Math.toRadians(det.ftcPose.elevation + 90 - Calibration.APRIL_CAMERA_INCLINE);
        return Math.sin(elevation) * det.ftcPose.range + Calibration.APRIL_CAMERA_HEIGHT;
    }

    /** Calculate the height of the detection based on trigonometry */
    double detectionXYDistance(AprilTagClusterDetection det){
        // Use built-in pose estimation which includes the camera position on robot
        double xDiff = det.metadata.fieldPosition.get(0) - det.robotPose.getPosition().x;
        double yDiff = det.metadata.fieldPosition.get(1) - det.robotPose.getPosition().y;
        return Math.hypot(xDiff, yDiff);
//        double elevation = Math.toRadians(det.ftcPose.elevation + 90 - Calibration.APRIL_CAMERA_INCLINE);
//        double bearingRads = Math.toRadians(det.ftcPose.bearing);
//        return Math.cos(elevation) * det.ftcPose.range + Calibration.APRIL_CAMERA_POS_Y;
    }

    /** Calculate the "true bearing" from robot to the detection, in radians. Includes camera position offset */
    double trueBearing(AprilTagClusterDetection det){
        double xDiff = det.metadata.fieldPosition.get(0) - det.robotPose.getPosition().x;
        double yDiff = det.metadata.fieldPosition.get(1) - det.robotPose.getPosition().y;
        double xyBearing = Math.atan2(yDiff, xDiff);
        double heading = det.robotPose.getOrientation().getYaw(AngleUnit.RADIANS) + Math.PI/2;
        return AngleUnit.normalizeRadians(xyBearing - heading);
    }

    /** Calculate the "true yaw" from detection to the robot (angular position around the detection). Includes camera position offset */
    double trueYawPositionDeg(AprilTagClusterDetection det){
        double xDiff = det.robotPose.getPosition().x - det.metadata.fieldPosition.get(0);
        double yDiff = det.robotPose.getPosition().y - det.metadata.fieldPosition.get(1);
        // Hack to normalize angles based on tag direction. If we're on the left of the tag, flip around to the other side.
        if( xDiff < 0 ){
            xDiff = -xDiff;
            yDiff = -yDiff;
        }
        return Math.toDegrees( AngleUnit.normalizeRadians(Math.atan2(yDiff, xDiff)) );
    }

    /** Determine whether the detected hive is in the "up" position */
    boolean hiveIsTippedUp(AprilTagDetection det){
        return Math.abs(det.ftcPose.roll) < 90  // Not reading hive from wrong side
            && detectionHeight(det) >= Calibration.APRIL_HIVE_MIN_HEIGHT;
    }

    /** Wait for the camera to reach STREAMING state. Return true if it does. */
    boolean waitForCameraStreaming(int timeout_ms){
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            telemetry.addData("waitForCameraStreaming", "Waiting (timeout in %d ms)", timeout_ms);
            telemetry.update();
            while (timeout_ms > 0 && (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)) {
                sleep(20);
                timeout_ms -= 20;
            }
            telemetry.addData("waitForCameraStreaming", "Ready");
            telemetry.update();
        }
        return true;
    }

    /** Manually set the camera gain and exposure.
     Can only be called AFTER calling initAprilTag();
     Returns true if controls are set.
     */
    public boolean setManualExposure(int exposureMS, int gain)
    {
        // Ensure Vision Portal has been setup.
        if (visionPortal == null) {
            return false;
        }

        // Wait for the camera to be open
        if( ! waitForCameraStreaming(2000) ){
            return false;
        }

        // Set exposure.  Make sure we are in Manual Mode for these values to take effect.
        ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
        if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
            exposureControl.setMode(ExposureControl.Mode.Manual);
            sleep(50);
        }
        exposureControl.setExposure((long)exposureMS, TimeUnit.MILLISECONDS);
        sleep(20);

        // Set Gain.
        GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
        gainControl.setGain(gain);
        sleep(20);
        return (true);
    }

    /** Helper class to return multiple values from readCameraSettings() */
    public static class GainExposureLimits{
        public final int minGain;
        public final int maxGain;
        public final int minExposure;
        public final int maxExposure;
        public GainExposureLimits(int minGain, int maxGain, int minExposure, int maxExposure) {
            this.minGain = minGain;
            this.maxGain = maxGain;
            this.minExposure = minExposure;
            this.maxExposure = maxExposure;
        }
    }

    /** Read this camera's minimum and maximum Exposure and Gain settings.
        Can only be called AFTER calling initAprilTag();
     */
    public GainExposureLimits getCameraSettings() {
        // Ensure Vision Portal has been setup.
        if (visionPortal == null) {
            return null;
        }

        // Wait for the camera to be open
        if( ! waitForCameraStreaming(2000) ){
            return null;
        }

        // Get camera control values
        ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
        int minExposure = (int)exposureControl.getMinExposure(TimeUnit.MILLISECONDS) + 1;
        int maxExposure = (int)exposureControl.getMaxExposure(TimeUnit.MILLISECONDS);

        GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
        int minGain = gainControl.getMinGain();
        int maxGain = gainControl.getMaxGain();

        return new GainExposureLimits(minGain, maxGain, minExposure, maxExposure);
    }

    /**
     * Sleeps for the given amount of milliseconds, or until the thread is interrupted (which usually
     * indicates that the OpMode has been stopped).
     * <p>This is simple shorthand for {@link Thread#sleep(long) sleep()}, but it does not throw {@link InterruptedException}.</p>
     *
     * @param milliseconds amount of time to sleep, in milliseconds
     * @see Thread#sleep(long)
     */
    private void sleep(long milliseconds) {
        try {
            Thread.sleep(milliseconds);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }
}
