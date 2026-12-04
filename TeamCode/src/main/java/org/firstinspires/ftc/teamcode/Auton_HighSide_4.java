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


@Autonomous(name="High Side 4.0", group="Robot")
public class Auton_HighSide_4 extends Auton_Basic {

    // Starting position and heading:
    /** Inches: Center of robot to left wall */
    public static final double STARTING_X       = 135;
    /** Inches: Center of robot to driver wall */
    public static final double STARTING_Y       = 9 + 52;
    /** Degrees: Counterclockwise rotation from facing right wall */
    public static final double STARTING_HEADING = 180;

    @Override
    public String modeDescription(){
        return "Fire catapult, drain flower, shoot again on EITHER hive";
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

        // Step 1 line up and fire while also moving forward a few inches
        autoAlignAndFireFromWall(15);

        // rotate to face driver wall, then slide over to flower
        autoSlideToRightFlower();

        // Drain flower
        autoDrainFlower();

        // Slide back over to hive so we can check if it's still tipped up
        //autoSlideToAbout(Poses.RIGHT_HIVE_CHECK);

        // Check if the hive is still tipped up. If so, shoot again
       // if( checkIfHiveIsTippedUp() ){
//            // Line up a little better
//            autoSlideToAbout(Poses.RIGHT_FIRING);
//            intakeOff();
//
//            // Shoot again!
//            autoAlignAndFire(25);
//
//            // Rotate 90 degrees to the right, so dual distance sensors face the driver wall
//            autoSlideToAbout(8*12, Calibration.AUTON_STRAFE_DIST+9,90);
//
//            // Strafe along driver wall until we're 42 inches from the left wall
//            autoStrafeAlongWallToDistance(42);
//
//            // backup to wall and hold wall distance in case we get bumped
//            autoHoldDistance(Calibration.AUTON_DIST_PARKING_REAR);
//        }
//        else {
            // Hive was already tipped. Drive across to other side and shoot
            //autoRotateToAbout(0);
            intakeOff();
            autoSlideToAbout(Poses.RIGHT_TO_LEFT_WAYPOINT);

            // Line up to ideal firing pose
            //autoSlideToAbout(Poses.LEFT_FIRING);

            // Shoot again!
            autoAlignAndFire(27);

            // Grab the low-side flower now

            // step 3 turn around and approach flower
            autoSlideToLeftFlower();

            // step 4: Turn on intake and drain flower
            autoDrainFlower();

            // step 5: Turn back around towards hive
            autoSlideToAbout(Poses.LEFT_FIRING);
            intakeOff();

            // step 6: try to fire again
            autoAlignAndFire(27);

            // Slide over towards parking zone and rotate 90 so back faces driver wall:
            autoSlideToAbout(21, 42, 90);

            // Slide over slowly using distance sensors to let us slot in wherever we fit
            autoStrafeAlongWallToDistance(Calibration.AUTON_DIST_PARKING_REAR, Calibration.AUTON_DIST_PARKING_LEFT2);

            // Step 6: backup to wall and hold wall distances in case we get bumped
            // But stop at 30 seconds to avoid penalties
            autoHoldDistances(Calibration.AUTON_DIST_PARKING_REAR, Calibration.AUTON_DIST_PARKING_LEFT2);
        //}


        // Done! Now Auton_Basic.java will take over and disable drives and LED
    }
}
