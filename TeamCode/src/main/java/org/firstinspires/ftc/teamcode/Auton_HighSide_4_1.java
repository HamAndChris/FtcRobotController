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


@Autonomous(name="High Side 4.1", group="Robot")
public class Auton_HighSide_4_1 extends Auton_Basic {

    // Starting position and heading:
    /** Inches: Center of robot to left wall */
    public static final double STARTING_X       = 135;
    /** Inches: Center of robot to driver wall */
    public static final double STARTING_Y       = 9 + 52;
    /** Degrees: Counterclockwise rotation from facing right wall */
    public static final double STARTING_HEADING = 180;

    @Override
    public String modeDescription(){
        return "Shoot once on high side, twice on low side (transit through center)";
    }

    @Override
    public String placementInstructions(){
        return( "Flat against right wall, directly facing hive." );
    }

    // Function that performs the desired autonomous tasks. Override this to create new autons
    // without repeating all the setup code.
    @Override
    public void doAuton()
    {
        // Set starting position:
        localization.setPose(STARTING_X, STARTING_Y, STARTING_HEADING);

        setSlideSpeed(1.0);
        setRotateSpeed(1.0);

        // Step 1 line up and fire while also moving forward a few inches
        boolean fired = autoAlignAndFireFromWall(15);
        if( !fired ){
            // Camera must have failed. Just go park.
            autoSlideToAbout(Poses.RIGHT_HIVE_CHECK);
            autoParkRight();
        }

        // Start putting flower bar down while sliding over to right flower
        flowerBarDown();
        autoSlideTo(Poses.RIGHT_FLOWER);

        // Drain flower
        autoDrainFlower();
        autoDriveSideways(-12, 0.7);

        // Slide over to low side (which should now be tipped up), navigating through the center QUICKLY


        // EXPERIMENTAL: Reset yaw angle
        localization.setHeadingDeg( localization.getHeadingDeg() - 5 );

        //
        autoSlideToAbout(Poses.RIGHT_UNDER_HIVE);
        autoSlideToAbout(Poses.LEFT_UNDER_HIVE);

        // Take second shot!
        fired = auto360NoScope(Poses.LEFT_FIRING, 26);

        // Go back to normal speed for parking:
       // resetSlideSpeed();
        //resetRotateSpeed();

        if( !fired ){
            // We didn't shoot for some reason, go park instead
            autoParkLeft();
        } else {
            // We did fire. Grab the low-side flower and fire again

            // Turn around and approach flower
            flowerBarDown();
            autoSlideTo(Poses.LEFT_FLOWER);

            // Turn on intake and drain flower
            autoDrainFlower();

            // Third shot: Turn back around towards hive and fire immediately when tag is detected
            auto360NoScope(Poses.LEFT_FIRING, 27);

            // Slide over towards parking zone and rotate 90 so back faces driver wall, use distance sensors to choose
            // a side, then park there and hold with distance sensors:
            //autoParkLeft();

            // Fix for harmony with blue team auton: Go straight to left parking position
            autoSlideTo(Poses.PARKING_LEFT);
        }

        // Done! Now Auton_Basic.java will take over and disable drives and LED
    }
}
