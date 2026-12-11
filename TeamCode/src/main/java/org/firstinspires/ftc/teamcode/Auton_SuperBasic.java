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


@Autonomous(name="Super Basic - Chassis Only", group="Robot")
public class Auton_SuperBasic extends Auton_Basic {

    // Starting position and heading:
    /** Inches: Center of robot to left wall */
    public static final double STARTING_X       = 135;
    /** Inches: Center of robot to driver wall */
    public static final double STARTING_Y       = 9 + 52;
    /** Degrees: Counterclockwise rotation from facing right wall */
    public static final double STARTING_HEADING = 180;

    @Override
    public String modeDescription(){
        return String.format("Without using Extension Hub: %s", super.modeDescription());
    }

    // Note: Don't need to override doAuton() function here, since we want to do the same slide forward/right move,
    // and it doesn't call any Extension Hub devices.

    /** Initialize the hardware mapped devices. Available for override by auton modes that extend this one. */
    @Override
    public void initializeDevices() {

        // Initialize the chassis motors
        chassis = new Chassis(hardwareMap, telemetry);

        // Initialize the distance sensing algorithm:
        distances = new Distances(hardwareMap, telemetry);

        // Initialize the IMU and localization algorithm:
        localization = new Localization(hardwareMap, telemetry);

        // Just initialize this so we don't get null references
        aprilSensing = new AprilSensing(teamColor(), hardwareMap, telemetry, localization);
        // Initialize motion controls calculations
        motionControls = new MotionControls(localization, telemetry);
    }

    /** Return all the hardware devices to their "off" state. Available for override by auton modes that extend this one. */
    @Override
    public void shutdownDevices() {
        chassis.drive(0, 0, 0);
    }

    /** Delete this too. */
    @Override
    void doWinchStatemachine(boolean fireCatapult, boolean goToIdle) {
    }
}
