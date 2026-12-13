package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Shooter Test", group = "Test")
public class ShooterTest extends LinearOpMode {

    // ---------------- Constants ----------------
    private static final double START_VELOCITY = 0;
    private static final double VELOCITY_STEP = 50;
    private static final double MAX_VELOCITY = 2800;
    private static final double INTAKE_SCALE = 0.80;

    // ---------------- Hardware ----------------
    private DcMotorEx pollenTurret;
    private DcMotorEx nectarTurret;
    private DcMotorEx feeder;
    private DcMotor intake;

    // ---------------- State ----------------
    private double targetVelocity = START_VELOCITY;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() throws InterruptedException {

        // ---------------- Hardware map ----------------
        intake = hardwareMap.dcMotor.get("intake");
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        pollenTurret = hardwareMap.get(DcMotorEx.class, "pt");
        nectarTurret = hardwareMap.get(DcMotorEx.class, "nt");

        // ---------------- Shooter setup ----------------
        pollenTurret.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(13.6, 10.0, 0.0, 0.0)
        );

        nectarTurret.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(14.3, 15.0, 0.0, 0.0)
        );

        pollenTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenTurret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenTurret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pollenTurret.setDirection(DcMotorSimple.Direction.REVERSE);

        nectarTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarTurret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarTurret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Ready.");
        telemetry.addLine("D-pad UP/DOWN: shooter velocity +/- " + (int) VELOCITY_STEP);
        telemetry.addLine("Left trigger: transfer forward");
        telemetry.addLine("Right trigger: intake");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        while (opModeIsActive()) {

            // ---------------- Target velocity (D-pad) ----------------
            boolean dpadUp = gamepad1.dpad_up;
            boolean dpadDown = gamepad1.dpad_down;

            if (dpadUp && !lastDpadUp) {
                targetVelocity += VELOCITY_STEP;
            } else if (dpadDown && !lastDpadDown) {
                targetVelocity -= VELOCITY_STEP;
            }

            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;

            targetVelocity = Range.clip(targetVelocity, 0, MAX_VELOCITY);

            // ---------------- Shooter ----------------
            if(gamepad1.a) {
                pollenTurret.setVelocity(targetVelocity);
                nectarTurret.setVelocity(targetVelocity);
            } else {
                pollenTurret.setVelocity(0);
                nectarTurret.setVelocity(0);
            }

            // ---------------- Transfer (left trigger = forward) ----------------
            feeder.setPower(gamepad1.left_trigger);

            // ---------------- Intake (right trigger) ----------------
            // Negative power is intake direction, same as the main TeleOp.
            intake.setPower(-gamepad1.right_trigger * INTAKE_SCALE);

            // ---------------- Telemetry ----------------
            telemetry.addData("Target velocity", targetVelocity);
            telemetry.addData("Pollen velocity", pollenTurret.getVelocity());
            telemetry.addData("Nectar velocity", nectarTurret.getVelocity());
            telemetry.addData("Feeder power", feeder.getPower());
            telemetry.addData("Intake power", intake.getPower());
            telemetry.update();
        }

        // ---------------- Shutdown ----------------
        pollenTurret.setVelocity(0);
        pollenTurret.setPower(0);
        nectarTurret.setVelocity(0);
        nectarTurret.setPower(0);
        feeder.setPower(0);
        intake.setPower(0);
    }
}