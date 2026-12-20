package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;

/**
 * Holds the robot's last known field pose between OpModes.
 * PinpointLocalizer writes to it every update, so the pose from the end of
 * auto is still here when TeleOp starts (as long as the Robot Controller app
 * isn't restarted in between).
 */
public class PoseStorage {
    public static Pose2d currentPose = new Pose2d(0, 0, 0);
}