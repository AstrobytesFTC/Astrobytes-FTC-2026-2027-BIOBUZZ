package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.tutorials.TurretLimelightCluster;

/**
 * QualifierTeleOp1NoAutoAlign: field-centric drive + turrets/feeder/flower servos + Limelight auto-align.
 *
 * Alliance select (pressed during the match):
 *   gamepad2 X = RED  (tags 30-37)
 *   gamepad2 Y = BLUE (tags 38-45)
 *   Until one is pressed, auto-align uses the Limelight's primary target (no alliance filter).
 *
 * Auto-align:
 *   gamepad2 dpad_left  = ON
 *   gamepad2 dpad_right = OFF
 */
@TeleOp
public class QualifierTeleOp1NoAutoAlign extends LinearOpMode {

    // ---------------- Constants ----------------
    private static final double NORMAL_SPEED = 0.5;
    private static final double TURBO_SPEED = 1.0;
    private static final double STRAFE_CORRECTION = 1.1;
    private static final boolean INVERT_ALL_DRIVE = false;

    // Servo start positions for the aligners
    private static final double POLLEN_FORWARD = 0.3;
    private static final double NECTAR_FORWARD = 0.7;

    // Alliance tag ranges
    private static final int RED_MIN = 30;
    private static final int RED_MAX = 37;
    private static final int BLUE_MIN = 38;
    private static final int BLUE_MAX = 45;

    // ---------------- Hardware ----------------
    private DcMotor frontLeftMotor;
    private DcMotor backLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backRightMotor;

    private DcMotor intake;
    private DcMotorEx feeder;
    private DcMotorEx pollenTurret;
    private DcMotorEx nectarTurret;

    private CRServo flowerServo;
    private CRServo flowerServo2;

    private Limelight3A limelight;
    private final TurretLimelightCluster pollenAligner = new TurretLimelightCluster();
    private final TurretLimelightCluster nectarAligner = new TurretLimelightCluster();

    // ---------------- State ----------------
    private double polTargetVel = 1250;
    private double necTargetVel = 1600;

    // Non-blocking timer for flower servo
    private final ElapsedTime flowerTimer = new ElapsedTime();
    private boolean flowerRunning = false;

    // Auto-align + alliance
    private boolean alignOn = false;
    private static final int ALLIANCE_NONE = 0;
    private static final int ALLIANCE_RED = 1;
    private static final int ALLIANCE_BLUE = 2;
    private int alliance = ALLIANCE_NONE;   // not picked yet

    private String allianceText() {
        if (alliance == ALLIANCE_RED) return "RED (tags 30-37)";
        if (alliance == ALLIANCE_BLUE) return "BLUE (tags 38-45)";
        return "NOT SET (any tag) - press X or Y";
    }

    private void applyAlliance() {
        int min = -1, max = -1;   // -1 = no filter
        if (alliance == ALLIANCE_RED) { min = RED_MIN; max = RED_MAX; }
        if (alliance == ALLIANCE_BLUE) { min = BLUE_MIN; max = BLUE_MAX; }
        pollenAligner.setTargetTagRange(min, max);
        nectarAligner.setTargetTagRange(min, max);
        pollenAligner.resetTimer();
        nectarAligner.resetTimer();
    }

    // X = RED, Y = BLUE
    private void checkAllianceButtons() {
        if (gamepad2.x && alliance != ALLIANCE_RED) {
            alliance = ALLIANCE_RED;
            applyAlliance();
        } else if (gamepad2.y && alliance != ALLIANCE_BLUE) {
            alliance = ALLIANCE_BLUE;
            applyAlliance();
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {

        // ---------------- Hardware map ----------------
        frontLeftMotor = hardwareMap.dcMotor.get("fl");
        backLeftMotor = hardwareMap.dcMotor.get("bl");
        frontRightMotor = hardwareMap.dcMotor.get("fr");
        backRightMotor = hardwareMap.dcMotor.get("br");
        intake = hardwareMap.dcMotor.get("intake");
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        pollenTurret = hardwareMap.get(DcMotorEx.class, "pt");
        nectarTurret = hardwareMap.get(DcMotorEx.class, "nt");
        flowerServo = hardwareMap.get(CRServo.class, "fs");
        flowerServo2 = hardwareMap.get(CRServo.class, "fs2");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // ---------------- Drive setup ----------------
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        pollenTurret.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(13.6, 10.0, 0.0, 0.0));
        nectarTurret.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(14.3, 15.0, 0.0, 0.0));

        DcMotor[] drive = {frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor};
        for (DcMotor m : drive) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // ---------------- Turret setup ----------------
        pollenTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenTurret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenTurret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pollenTurret.setDirection(DcMotorSimple.Direction.REVERSE);

        nectarTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarTurret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarTurret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // ---------------- Vision setup ----------------
        pollenAligner.init(hardwareMap, "ps", POLLEN_FORWARD);
        nectarAligner.init(hardwareMap, "ns", NECTAR_FORWARD);

        pollenAligner.setkP(0.0015);
        pollenAligner.setkD(0.00003);
        nectarAligner.setkP(0.0010);
        nectarAligner.setkD(0.00003);

        pollenAligner.setOffset(0.0);
        nectarAligner.setOffset(0.0);

        applyAlliance();   // starts with no alliance filter until a button is pressed

        limelight.pipelineSwitch(0);   // pipeline 0 must be an AprilTag pipeline

        // ---------------- IMU ----------------
        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.DOWN)));
        imu.resetYaw();

        telemetry.addLine("Ready.");
        telemetry.addLine("Pick alliance during the match: gamepad2 X = RED, Y = BLUE");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        double headingOffset = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        pollenAligner.resetTimer();
        nectarAligner.resetTimer();
        limelight.start();

        while (opModeIsActive()) {

            // ---------------- Alliance select ----------------
            checkAllianceButtons();

            // ---------------- Drive (field-centric) ----------------
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double rawYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            if (gamepad1.options || gamepad1.back) {
                headingOffset = rawYaw;
            }
            double botHeading = AngleUnit.normalizeRadians(rawYaw - headingOffset);

            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            rotX *= STRAFE_CORRECTION;

            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

            double flP = (rotY + rotX + rx) / denominator;
            double blP = (rotY - rotX + rx) / denominator;
            double frP = (rotY - rotX - rx) / denominator;
            double brP = (rotY + rotX - rx) / denominator;

            double scale = gamepad1.right_bumper ? TURBO_SPEED : NORMAL_SPEED;
            if (INVERT_ALL_DRIVE) scale = -scale;

            frontLeftMotor.setPower(flP * scale);
            backLeftMotor.setPower(blP * scale);
            frontRightMotor.setPower(frP * scale);
            backRightMotor.setPower(brP * scale);

            // ---------------- Intake ----------------
            double intakePower = gamepad1.left_trigger - gamepad1.right_trigger;
            intake.setPower(intakePower * 0.8);

            // ---------------- Turrets ----------------
            if (gamepad2.a) {
                pollenTurret.setVelocity(polTargetVel);
            } else if (Math.abs(intakePower) > 0.05) {
                pollenTurret.setVelocity(-200); // Slow reverse when intake runs
            } else {
                pollenTurret.setVelocity(0);
            }

            if (gamepad2.b) {
                nectarTurret.setVelocity(necTargetVel);
            } else if (Math.abs(intakePower) > 0.05) {
                nectarTurret.setVelocity(-200); // Slow reverse when intake runs
            } else {
                nectarTurret.setVelocity(0);
            }

            if (gamepad2.back) {
                pollenTurret.setVelocity(0);
                nectarTurret.setVelocity(0);
            }

            // ---------------- Simultaneous Dual Flower Servos ----------------
            if (gamepad2.dpad_up) {
                flowerServo.setPower(1.0);
                flowerServo2.setPower(1.0);
                flowerTimer.reset();
                flowerRunning = true;
            } else if (gamepad2.dpad_down) {
                flowerServo.setPower(-1.0);
                flowerServo2.setPower(-1.0);
                flowerTimer.reset();
                flowerRunning = true;
            } else if (!flowerRunning || flowerTimer.milliseconds() >= 300) {
                flowerServo.setPower(0.0);
                flowerServo2.setPower(0.0);
                flowerRunning = false;
            }

            // ---------------- Feeder Control ----------------
            double pollenVel = pollenTurret.getVelocity();
            double nectarVel = nectarTurret.getVelocity();

            boolean pollenOnTarget = gamepad2.a && (Math.abs(pollenVel - polTargetVel) <= polTargetVel * .1);
            boolean nectarOnTarget = gamepad2.b && (Math.abs(nectarVel - necTargetVel) <= necTargetVel * .1);

            boolean autoFeed = false;
            if (gamepad2.a && gamepad2.b) {
                autoFeed = pollenOnTarget && nectarOnTarget;
            } else if (gamepad2.a) {
                autoFeed = pollenOnTarget;
            } else if (gamepad2.b) {
                autoFeed = nectarOnTarget;
            }

            if (gamepad2.left_bumper) {
                feeder.setPower(1.0);   // Manual feed forward
            } else if (gamepad2.right_bumper) {
                feeder.setPower(-0.65); // Slow reverse transfer
            } else if (autoFeed) {
                feeder.setPower(1.0);   // Auto feed on target speed
            } else if (Math.abs(intakePower) > 0.05) {
                feeder.setPower(intakePower > 0 ? -0.85 : 0.85);
            } else {
                feeder.setPower(0.0);
            }

            // ---------------- Limelight auto-align (dpad left = on, dpad right = off) ----------------
            if (gamepad2.dpad_left) alignOn = true;
            if (gamepad2.dpad_right) alignOn = false;

            LLResult result = limelight.getLatestResult();
            if (alignOn) {
                pollenAligner.update(result, telemetry, "Pollen");
                nectarAligner.update(result, telemetry, "Nectar");
            } else {
                pollenAligner.resetTimer();
                nectarAligner.resetTimer();
            }

            // ---------------- Telemetry ----------------
            telemetry.addData("ALLIANCE", allianceText());
            telemetry.addData("Auto-align", alignOn ? "ON" : "OFF");
            telemetry.addData("Tags seen", result != null ? result.getFiducialResults().size() : 0);
            telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
            telemetry.addData("Pollen vel", pollenTurret.getVelocity());
            telemetry.addData("Nectar vel", nectarTurret.getVelocity());
            telemetry.addData("Feeder power", feeder.getPower());
            telemetry.addData("Pollen servo pos", pollenAligner.getPosition());
            telemetry.addData("Nectar servo pos", nectarAligner.getPosition());
            telemetry.addData("Pollen error", pollenAligner.getLastError());
            telemetry.addData("Nectar error", nectarAligner.getLastError());
            telemetry.update();
        }

        // ---------------- Shutdown ----------------
        pollenTurret.setVelocity(0);
        pollenTurret.setPower(0);
        nectarTurret.setVelocity(0);
        nectarTurret.setPower(0);
        flowerServo.setPower(0);
        flowerServo2.setPower(0);
        pollenAligner.stop();
        nectarAligner.stop();
        limelight.stop();
    }
}