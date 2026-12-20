package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Revised Shooter Base", group = "TeleOp")
public class revisedShooter extends LinearOpMode {

    private CRServo blockerServo;
    private Servo pollenServo;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean isRunning = false;
    private double currentPower = 0.0;

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    @Override
    public void runOpMode() throws InterruptedException {

        blockerServo = hardwareMap.get(CRServo.class, "bs");
        pollenServo = hardwareMap.get(Servo.class, "ps");

        telemetry.addLine("CRServo Blocker Controller Ready.");
        telemetry.addLine("D-Pad UP / X = Forward (0.4s)");
        telemetry.addLine("D-Pad DOWN / B = Backward (0.4s)");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            boolean dpadUp = gamepad1.dpad_up || gamepad1.x;
            boolean dpadDown = gamepad1.dpad_down || gamepad1.b;

            // Trigger Forward (0.4s)
            if (dpadUp && !lastDpadUp && !isRunning) {
                currentPower = 1.0;
                timer.reset();
                isRunning = true;
            }
            // Trigger Backward (0.4s)
            else if (dpadDown && !lastDpadDown && !isRunning) {
                currentPower = -1.0;
                timer.reset();
                isRunning = true;
            }

            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;

            // Timer check for 0.4s pulse
            if (isRunning) {
                if (timer.seconds() >= 0.4) {
                    currentPower = 0.0;
                    isRunning = false;
                }
            }
            double pollenServoPower = gamepad1.left_stick_x;




            if(gamepad1.a){
                pollenServo.setPosition(0);
            }
            if(gamepad1.b){
                pollenServo.setPosition(0.5);
            }
            if(gamepad1.x){
                pollenServo.setPosition(1);
            }
            if(gamepad1.y){
                pollenServo.setPosition(0.25);
            }
            if(gamepad1.left_bumper){
                pollenServo.setPosition(0.3);
            }
            if(gamepad1.right_bumper){
                pollenServo.setPosition(-1);
            }

            blockerServo.setPower(currentPower);

            telemetry.addData("Blocker Power", currentPower);
            telemetry.addData("Running", isRunning);
            telemetry.addData("Timer (s)", "%.2f", timer.seconds());
            telemetry.addData("Pollen Servo Position", pollenServo.getPosition());
            telemetry.addData("Pollen Servo Target", gamepad1.left_stick_x);
            telemetry.addLine("LEFTSTICKX = pollen servo position");
            telemetry.addLine("D-Pad UP / X = Forward (0.4s)");
            telemetry.addLine("D-Pad DOWN / B = Backward (0.4s)");
            telemetry.update();

            sleep(20);
        }

        blockerServo.setPower(0.0);
    }
}
