package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

/**
 * Helper class for passing drive commands around as a single object
 */
public class DriveCommand {
    public double forward, right, rotate;

    public DriveCommand(double forward, double right, double rotate) {
        this.forward = forward;
        this.right = right;
        this.rotate = rotate;
    }

    /** Returns a zeroed-out DriveCommand object */
    public static DriveCommand stopped(){
        return new DriveCommand(0,0,0);
    }

    @NonNull
    @Override
    public String toString() {
        return String.format("[%.2f, %.2f, %.2f]", forward, right, rotate);
    }
}
