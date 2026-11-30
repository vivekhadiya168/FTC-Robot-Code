package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class PedroPositionLock {

    private final Follower follower;
    private Pose lockedPose = null;
    private boolean locked = false;

    // ==============================
    // INITIALIZE PEDRO
    // ==============================

    public PedroPositionLock(HardwareMap hardwareMap) {
        follower = Constants.create(hardwareMap);
        follower.setPose(PoseFactory.degrees().of(0, 0, 0));
        follower.stop();
    }

    // ==============================
    // UPDATE LOCALIZATION OR POSITION HOLD
    // ==============================

    public void update() {
        if (locked) {
            // Pedro is allowed to command the drive motors only here.
            follower.update();
        } else {
            // No follower.update(): update localization without drive commands.
            follower.localizer.update();
        }
    }

    // ==============================
    // LOCK CURRENT POSITION
    // ==============================

    public void lock() {
        if (!locked) {
            // Refresh localization before capturing the hold position.
            follower.localizer.update();
            lockedPose = follower.pose();
            follower.hold(lockedPose);
            locked = true;
        }
    }

    // ==============================
    // UNLOCK POSITION
    // ==============================

    public void unlock() {
        if (locked) {
            locked = false;
            lockedPose = null;
            // Cancel the hold. DriveRobot takes over immediately in DriveTest.
            follower.stop();
        }
    }

    // ==============================
    // GETTERS
    // ==============================

    public boolean isLocked() {
        return locked;
    }

    public Pose getPose() {
        return follower.pose();
    }

    public Pose getLockedPose() {
        return lockedPose;
    }

    public Follower.Mode getMode() {
        return follower.mode();
    }

    // ==============================
    // SAFETY STOP
    // ==============================

    public void stop() {
        locked = false;
        lockedPose = null;
        follower.stop();
        // Do not call follower.update() after stopping.
    }
}
