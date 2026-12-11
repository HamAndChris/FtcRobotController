/* Copyright (c) 2025 FIRST. All rights reserved.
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
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.*;

/**
 * This OpMode strips out everything but basic chassis controls. It may be useful if the Expansion Hub dies, or some
 * other fault occurs which does not allow usage of the Standard teleoperation OpMode.
 *
 */
@TeleOp(name = "Chassis Only", group = "B")
//@Disabled
public class Teleop_NoExpansionHub extends OpMode
{
    // Helper files:
    private Localization localization;
    private Chassis      chassis;

    // FPS profiling:
    private final Deque<Double> timestamps = new ArrayDeque<>();
    private static final int FPS_SAMPLES = 3;
    private List<LynxModule> allHubs;
    private String modeString;

    @Override
    public void init()
    {
        // Initialize the chassis motors
        chassis = new Chassis(hardwareMap, telemetry);

        // Initialize the IMU and localization algorithm:
        localization = new Localization(hardwareMap, telemetry);

        // Set the control and expansion hub to "bulk read" mode to improve performance
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // There is nothing for a second operator to operate, so forget about dual gamepad mode.
        modeString = "CHASSIS ONLY (Single Gamepad)";
    }

    @Override
    public void init_loop()
    {
        // Clear cached hardware reads to speed up I/O access:
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        displayFPS(modeString);

        // Read IMU:
        localization.update();

        telemetry.update();
    }

    @Override
    public void loop() {

        // Clear cached hardware reads to speed up I/O access:
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        displayFPS(modeString);

        // Read IMU:
        localization.update();

        /* *************** Yaw orientation reset logic ************* */

        if( gamepad1.rightStickButtonWasPressed() ){
            // Right stick button is pressed. Treat the robot facing away from driver as "forward" so it must be rotated 90 degrees
            localization.setHeadingDeg(90);
        }

        /* *************** Chassis Movement Controls *************** */

        // Get chassis stick inputs, applying parabolic transform:
        double forward = -(gamepad1.left_stick_y * Math.abs(gamepad1.left_stick_y)) * Calibration.TELEOP_POWER_LEVEL;
        double right = gamepad1.left_stick_x * Math.abs(gamepad1.left_stick_x) * Calibration.TELEOP_POWER_LEVEL;
        double rotate = gamepad1.right_stick_x * Math.abs(gamepad1.right_stick_x) * Calibration.TELEOP_POWER_LEVEL;

        // Apply field relative conversion:
        if( Calibration.USE_FIELD_RELATIVE ){
            DriveCommand fieldRelativeCmd = localization.convertFieldRelative(forward, right, rotate);
            forward = fieldRelativeCmd.forward;
            right = fieldRelativeCmd.right;
            rotate = fieldRelativeCmd.rotate;
        }

        // Apply gamepad inputs commands:
        chassis.drive(forward, right, rotate);

        // Send all telemetry to driver station:
        telemetry.update();
    }

    // Record a call and report telemetry the calculated calls-per-second over the last few calls.
    // Make sure you always call this at the beginning of each loop in doAuton()
    void displayFPS(String label) {

        // Get current timestamp:
        double now = time;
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

        telemetry.addData(label, "%.2f s, %.1f FPS", now, fps);
    }
}
