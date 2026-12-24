
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "justShooter", group = "TeleOp")
public class newRobotTest extends LinearOpMode {

    // ---------------- Hardware ----------------

    private DcMotor feeder;
    private DcMotorEx complaintTurret;

    private Servo complianceServo;
    private Servo hoodServo;

    private IMU imu;

    // ---------------- Compliance Servo ----------------

    private double complianceServoPosition = 0.5;

    private static final double COMPLIANCE_SERVO_SPEED = 0.003;
    private static final double JOYSTICK_DEADZONE = 0.10;

    private static final double SERVO_UP_POSITION = 0.6339;
    private static final double SERVO_DOWN_POSITION = 0.5403;
    //5503

    // ---------------- Hood Servo ----------------

    private double hoodServoPosition = 0.5;

    private static final double HOOD_SERVO_SPEED = 0.003;
    private static final double HOOD_JOYSTICK_DEADZONE = 0.10;

    // ---------------- Turret Velocity ----------------

    private double complaintTargetVelocity = 1750.0;

    private static final double VELOCITY_STEP = 50.0;
    private static final double MAX_VELOCITY = 2800.0;

    // ---------------- Button States ----------------

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() throws InterruptedException {

        // ---------------- Hardware Mapping ----------------

        feeder = hardwareMap.dcMotor.get("feeder");

        complaintTurret = hardwareMap.get(
                DcMotorEx.class, "ct"
        );

        complianceServo = hardwareMap.get(
                Servo.class, "cs"
        );

        hoodServo = hardwareMap.get(
                Servo.class, "hs"
        );

        // ---------------- Turret Setup ----------------

        complaintTurret.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        complaintTurret.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        complaintTurret.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        // ---------------- IMU Setup ----------------

        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.DOWN
                )
        ));

        imu.resetYaw();

        // ---------------- Telemetry ----------------

        telemetry.addLine("Just Shooter Ready.");
        telemetry.addLine("A = Turret Reverse");
        telemetry.addLine("B = Turret Forward");
        telemetry.addLine("D-pad UP/DOWN = Velocity + Servo Presets");
        telemetry.addLine("Left Stick X = Compliance Servo");
        telemetry.addLine("Right Stick X = Hood Servo");
        telemetry.addLine("Right Trigger = Feeder");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ---------------- Initial Servo Positions ----------------

        complianceServo.setPosition(complianceServoPosition);
        hoodServo.setPosition(hoodServoPosition);

        // ---------------- Main Loop ----------------

        while (opModeIsActive()) {

            // ---------------- Feeder Control ----------------

            double feederPower = gamepad1.right_trigger;
            feeder.setPower(feederPower);

            // ---------------- D-pad Input ----------------

            boolean dpadUp = gamepad1.dpad_up;
            boolean dpadDown = gamepad1.dpad_down;

            // ---------------- Turret Velocity Adjustment ----------------

            if (dpadUp && !lastDpadUp) {
                complaintTargetVelocity += VELOCITY_STEP;
            }

            if (dpadDown && !lastDpadDown) {
                complaintTargetVelocity -= VELOCITY_STEP;
            }

            complaintTargetVelocity = Range.clip(
                    complaintTargetVelocity,
                    0.0,
                    MAX_VELOCITY
            );

            // ---------------- Turret Motor Control ----------------

            if (gamepad1.a) {
                complaintTurret.setVelocity(-complaintTargetVelocity);
            }
            else if (gamepad1.b) {
                complaintTurret.setVelocity(complaintTargetVelocity);
            }
            else {
                complaintTurret.setVelocity(0.0);
            }

            // ---------------- Compliance Servo Control ----------------

            double complianceInput = gamepad1.left_stick_x;

            // D-pad presets

            if (dpadUp && !lastDpadUp) {
                complianceServoPosition = SERVO_UP_POSITION;
            }

            if (dpadDown && !lastDpadDown) {
                complianceServoPosition = SERVO_DOWN_POSITION;
            }

            // Fine joystick adjustment

            if (Math.abs(complianceInput) >= JOYSTICK_DEADZONE) {
                complianceServoPosition +=
                        complianceInput * COMPLIANCE_SERVO_SPEED;
            }

            complianceServoPosition = Range.clip(
                    complianceServoPosition,
                    0.0,
                    1.0
            );

            complianceServo.setPosition(complianceServoPosition);

            // ---------------- Hood Servo Control ----------------

            double hoodInput = gamepad1.right_stick_x;

            // Fine joystick adjustment

            if (Math.abs(hoodInput) >= HOOD_JOYSTICK_DEADZONE) {
                hoodServoPosition +=
                        hoodInput * HOOD_SERVO_SPEED;
            }

            hoodServoPosition = Range.clip(
                    hoodServoPosition,
                    0.0,
                    1.0
            );

            hoodServo.setPosition(hoodServoPosition);

            // ---------------- Update Button States ----------------

            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;

            // ---------------- Telemetry ----------------

            telemetry.addData("Feeder Power", feederPower);

            telemetry.addData(
                    "Turret Target Velocity",
                    complaintTargetVelocity
            );

            telemetry.addData(
                    "Turret Measured Velocity",
                    complaintTurret.getVelocity()
            );

            telemetry.addData(
                    "Compliance Servo Position",
                    "%.4f",
                    complianceServoPosition
            );

            telemetry.addData(
                    "Hood Servo Position",
                    "%.4f",
                    hoodServoPosition
            );

            telemetry.update();
        }

        // ---------------- Shutdown ----------------

        feeder.setPower(0);
        complaintTurret.setVelocity(0.0);
    }
}
