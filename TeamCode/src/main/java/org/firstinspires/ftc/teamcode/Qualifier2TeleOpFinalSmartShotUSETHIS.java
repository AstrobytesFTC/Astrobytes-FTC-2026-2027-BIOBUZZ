package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class Qualifier2TeleOpFinalSmartShotUSETHIS extends LinearOpMode {

    // Starting alliance. Can be switched with buttons during INIT or the match:
    //   Gamepad 2 X = BLUE tags (38-45)
    //   Gamepad 2 Y = RED tags  (30-37)
    private boolean blueAlliance = true;

    // ---------------- Drive constants ----------------
    private static final double NORMAL_SPEED = 0.5;
    private static final double TURBO_SPEED = 1.0;
    private static final double STRAFE_CORRECTION = 1.1;
    private static final boolean INVERT_ALL_DRIVE = false;

    // ---------------- Turret motor constants ----------------
    private static final double POLLEN_TARGET_VELOCITY = 1750;
    private static final double NECTAR_TARGET_VELOCITY = 1475;

    // ---------------- Turret servo constants ----------------
    private static final double POLLEN_FORWARD = 1.0;
    private static final double NECTAR_FORWARD = 1.0;

    // Manual turret control. Flip a sign to -1.0 if that turret moves the wrong way.
    private static final double MANUAL_TURRET_SPEED = 0.02;
    private static final double JOYSTICK_DEADZONE = 0.10;
    private static final double POLLEN_STICK_SIGN = 0.5;
    private static final double NECTAR_STICK_SIGN = 0.5;

    // ---------------- Flower positional servo presets ----------------
    private static final double FLOWER1_UP = 0.80;
    private static final double FLOWER1_DOWN = 0.4;
    private static final double FLOWER2_UP = 0.80;
    private static final double FLOWER2_DOWN = 0.4;

    // ---------------- Hardware ----------------
    private DcMotor frontLeftMotor;
    private DcMotor backLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backRightMotor;

    private DcMotor intake;
    private DcMotorEx feeder;
    private DcMotorEx pollenTurret;
    private DcMotorEx nectarTurret;

    private Servo flowerServo;
    private Servo flowerServo2;

    private IMU imu;
    private Limelight3A limelight;

    // The aligners own the turret servos (ps / ns) and are used in both modes.
    private final TurretLimelightCluster pollenAligner = new TurretLimelightCluster();
//    private final TurretLimelightCluster nectarAligner = new TurretLimelightCluster();

    // ---------------- State ----------------
    private boolean isFlowerUp = true;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    // Auto-feed timer & 2-second target velocity stability timer
    private final ElapsedTime autoFeedTimer = new ElapsedTime();
    private final ElapsedTime velocityStableTimer = new ElapsedTime();
    private static final double AUTO_FEED_DURATION = 1.5;
    private boolean autoFeedActive = false;
    private boolean velocityStable = false;
    private boolean lastTargetReached = false;

    // Intake speed boost state (Base: 80%, Boost: 85%)
    private boolean intakeHighSpeed = false;
    private boolean lastOptions = false;

    // Turret mode. Starts MANUAL.
    //   Gamepad 2 D-pad LEFT  = AUTO (Limelight)
    //   Gamepad 2 D-pad RIGHT = MANUAL (joysticks)
    private boolean alignOn = false;

    // Shoot sequences. Gamepad 2 RIGHT trigger = pollen, LEFT trigger = nectar, BACK = cancel
    private enum Shot { IDLE, SPIN_UP, SHOOT, REVERSE }

    private Shot pollenShot = Shot.IDLE;
    private final ElapsedTime pollenTimer = new ElapsedTime();
    private boolean lastPollenButton = false;
    private int pollenCycles = 0;

    private Shot nectarShot = Shot.IDLE;
    private final ElapsedTime nectarTimer = new ElapsedTime();
    private boolean lastNectarButton = false;
    private int nectarCycles = 0;

    private double manualTurretControl(double joystick, double currentPosition) {
        if (Math.abs(joystick) < JOYSTICK_DEADZONE) {
            return currentPosition;
        }
        return Range.clip(currentPosition + joystick * MANUAL_TURRET_SPEED, 0.0, 1.0);
    }

    // ---------------- Pollen shoot sequence ----------------
    private boolean runPollenShooter(boolean button, boolean cancel) {
        boolean pressed = button && !lastPollenButton;
        lastPollenButton = button;

        if (cancel && pollenShot != Shot.IDLE) {
            stopPollenShooter();
        } else if (pressed && !cancel && pollenShot == Shot.IDLE && nectarShot == Shot.IDLE) {
            pollenCycles = 0;
            setPollenShot(Shot.SPIN_UP);
        }
        if (pollenShot == Shot.IDLE) return false;

        pollenTurret.setVelocity(POLLEN_TARGET_VELOCITY);

        switch (pollenShot) {
            case SPIN_UP:
                feeder.setPower(0);
                double error = Math.abs(pollenTurret.getVelocity() - POLLEN_TARGET_VELOCITY);
                if (error <= POLLEN_TARGET_VELOCITY * 0.05 || pollenTimer.seconds() >= 1.5) {
                    setPollenShot(Shot.SHOOT);
                }
                break;
            case SHOOT:
                feeder.setPower(1.0);
                if (pollenTimer.seconds() >= 0.4) setPollenShot(Shot.REVERSE);
                break;
            case REVERSE:
                feeder.setPower(-0.65);
                if (pollenTimer.seconds() >= 0.6) {
                    pollenCycles++;
                    if (pollenCycles >= 2) stopPollenShooter();
                    else setPollenShot(Shot.SHOOT);
                }
                break;
            default:
                break;
        }
        return pollenShot != Shot.IDLE;
    }

    private void setPollenShot(Shot next) {
        pollenShot = next;
        pollenTimer.reset();
    }

    private void stopPollenShooter() {
        pollenShot = Shot.IDLE;
        feeder.setPower(0);
        pollenTurret.setVelocity(0);
    }

    // ---------------- Nectar shoot sequence ----------------
    private boolean runNectarShooter(boolean button, boolean cancel) {
        boolean pressed = button && !lastNectarButton;
        lastNectarButton = button;

        if (cancel && nectarShot != Shot.IDLE) {
            stopNectarShooter();
        } else if (pressed && !cancel && nectarShot == Shot.IDLE && pollenShot == Shot.IDLE) {
            nectarCycles = 0;
            setNectarShot(Shot.SPIN_UP);
        }
        if (nectarShot == Shot.IDLE) return false;

        nectarTurret.setVelocity(NECTAR_TARGET_VELOCITY);

        switch (nectarShot) {
            case SPIN_UP:
                feeder.setPower(0);
                double error = Math.abs(nectarTurret.getVelocity() - NECTAR_TARGET_VELOCITY);
                if (error <= NECTAR_TARGET_VELOCITY * 0.05 || nectarTimer.seconds() >= 1.5) {
                    setNectarShot(Shot.SHOOT);
                }
                break;
            case SHOOT:
                feeder.setPower(1.0);
                if (nectarTimer.seconds() >= 0.5) setNectarShot(Shot.REVERSE);
                break;
            case REVERSE:
                feeder.setPower(-0.65);
                if (nectarTimer.seconds() >= 0.5) {
                    nectarCycles++;
                    if (nectarCycles >= 2) stopNectarShooter();
                    else setNectarShot(Shot.SHOOT);
                }
                break;
            default:
                break;
        }
        return nectarShot != Shot.IDLE;
    }

    private void setNectarShot(Shot next) {
        nectarShot = next;
        nectarTimer.reset();
    }

    private void stopNectarShooter() {
        nectarShot = Shot.IDLE;
        feeder.setPower(0);
        nectarTurret.setVelocity(0);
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

        flowerServo = hardwareMap.get(Servo.class, "fs");
        flowerServo2 = hardwareMap.get(Servo.class, "fs2");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // ---------------- Drive setup ----------------
        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor[] drive = {
                frontLeftMotor, backLeftMotor, frontRightMotor, backRightMotor
        };

        for (DcMotor motor : drive) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // ---------------- Turret motor setup ----------------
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

        // ---------------- Turret servo / Limelight setup ----------------
        pollenAligner.init(hardwareMap, "ps", POLLEN_FORWARD);
//        nectarAligner.init(hardwareMap, "ns", 0.7);

        pollenAligner.setkP(0.0015);
        pollenAligner.setkD(0.00003);

        // nectarAligner.setkP(0.0010);
        // nectarAligner.setkD(0.00003);

        pollenAligner.setOffset(0.0);
        // nectarAligner.setOffset(0.0);

        applyAlliance();

        // Pipeline 0 must be configured as an AprilTag pipeline.
        limelight.pipelineSwitch(0);

        // ---------------- Flower servo init ----------------
        // Servos receive no position commands during INIT; positioned after START
        isFlowerUp = true;

        // ---------------- IMU setup ----------------
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.DOWN
        )));
        imu.resetYaw();

        // Init loop: pick the alliance before pressing START.
        while (!isStarted() && !isStopRequested()) {
            checkAllianceButtons();

            telemetry.addLine("Ready.");
            telemetry.addData("ALLIANCE", allianceName());
            telemetry.addData("Auto-align tags", tagRangeText());
            telemetry.addData("FLOWER", "UP");
            telemetry.addLine("Gamepad 2 X: BLUE   |   Gamepad 2 Y: RED");
            telemetry.addLine("Gamepad 2 D-pad LEFT: Turrets AUTO");
            telemetry.addLine("Gamepad 2 D-pad RIGHT: Turrets MANUAL");
            telemetry.addLine("Left stick X: Pollen   |   Right stick X: Nectar");
            telemetry.update();

            sleep(20);
        }

        waitForStart();
        if (isStopRequested()) return;

        // Position flower servos after match START (no movement during INIT)
        flowerServo.setPosition(FLOWER1_UP);
        flowerServo2.setPosition(FLOWER2_UP);

        double headingOffset =
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // Nectar aligner locks to 0.5 position and stays fixed
//        nectarAligner.moveTo(0.5);

        limelight.start();

        while (opModeIsActive()) {

            // ---------------- Field-centric drive ----------------
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double rawYaw =
                    imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // Toggle intake speed (Base 80% vs Boost 85%) on Gamepad 1 Options
            boolean optionsPressed = gamepad1.options;
            if (optionsPressed && !lastOptions) {
                intakeHighSpeed = !intakeHighSpeed;
            }
            lastOptions = optionsPressed;

            // Reset field-centric forward direction on Gamepad 1 Back button.
            if (gamepad1.back) {
                headingOffset = rawYaw;
            }

            double botHeading =
                    AngleUnit.normalizeRadians(rawYaw - headingOffset);

            double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
            double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            rotX *= STRAFE_CORRECTION;

            double denominator =
                    Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);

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
            double intakeScale = intakeHighSpeed ? 0.85 : 0.80;
            double intakePower = (gamepad1.left_trigger - gamepad1.right_trigger) * intakeScale;
            intake.setPower(intakePower);

            // ---------------- Shoot sequences ----------------
            boolean pollenShooting = runPollenShooter(gamepad2.right_trigger > 0.5, gamepad2.back);
            boolean nectarShooting = runNectarShooter(gamepad2.left_trigger > 0.5, gamepad2.back);
            boolean shooting = pollenShooting || nectarShooting;

            // ---------------- Turret motor velocity control ----------------
            if (!pollenShooting) {
                if (gamepad2.a) {
                    pollenTurret.setVelocity(POLLEN_TARGET_VELOCITY);
                } else if (Math.abs(intakePower) > 0.05) {
                    pollenTurret.setVelocity(-200);
                } else {
                    pollenTurret.setVelocity(0);
                }
            }

            if (!nectarShooting) {
                if (gamepad2.b) {
                    nectarTurret.setVelocity(NECTAR_TARGET_VELOCITY);
                } else if (Math.abs(intakePower) > 0.05) {
                    nectarTurret.setVelocity(-200);
                } else {
                    nectarTurret.setVelocity(0);
                }
            }

            if (gamepad2.back) {
                pollenTurret.setVelocity(0);
                nectarTurret.setVelocity(0);
            }

            // ---------------- Flower positional servos ----------------
            boolean dpadUp = gamepad2.dpad_up;
            boolean dpadDown = gamepad2.dpad_down;

            if (dpadUp && !lastDpadUp) {
                isFlowerUp = true;
                flowerServo.setPosition(FLOWER1_UP);
                flowerServo2.setPosition(FLOWER2_UP);
            } else if (dpadDown && !lastDpadDown) {
                isFlowerUp = false;
                flowerServo.setPosition(FLOWER1_DOWN);
                flowerServo2.setPosition(FLOWER2_DOWN);
            }

            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;

            // ---------------- Feeder control ----------------
            double pollenVel = pollenTurret.getVelocity();
            double nectarVel = nectarTurret.getVelocity();

            boolean pollenOnTarget = gamepad2.a
                    && Math.abs(pollenVel - POLLEN_TARGET_VELOCITY) <= POLLEN_TARGET_VELOCITY * 0.05;

            boolean nectarOnTarget = gamepad2.b
                    && Math.abs(nectarVel - NECTAR_TARGET_VELOCITY) <= NECTAR_TARGET_VELOCITY * 0.05;

            boolean targetReached = false;

            if (gamepad2.a && gamepad2.b) {
                targetReached = pollenOnTarget && nectarOnTarget;
            } else if (gamepad2.a) {
                targetReached = pollenOnTarget;
            } else if (gamepad2.b) {
                targetReached = nectarOnTarget;
            }

            // Start 1.5-second auto-feed timer when target velocity is first reached
            if (targetReached && !lastTargetReached) {
                autoFeedTimer.reset();
                autoFeedActive = true;
            }
            lastTargetReached = targetReached;

            // Stop auto-feed after 1.5 seconds
            if (autoFeedActive && autoFeedTimer.seconds() >= AUTO_FEED_DURATION) {
                autoFeedActive = false;
            }

            if (shooting) {
                autoFeedActive = false; // the shoot sequence owns the feeder
            } else if (gamepad2.left_bumper) {
                feeder.setPower(1.0);
            } else if (gamepad2.right_bumper) {
                feeder.setPower(-0.65); // Reduced reverse power (moves down/back a little less)
            } else if (autoFeedActive || targetReached) {
                feeder.setPower(1.0); // Runs for 1.5 seconds once target speed is reached
            } else if (Math.abs(intakePower) > 0.05) {
                feeder.setPower(intakePower > 0 ? -0.65 : 0.65); // Reduced reverse intake power
            } else {
                feeder.setPower(0.0);
            }

            // ---------------- Turret mode switch ----------------
            if (gamepad2.dpad_left) {
                alignOn = true;
            } else if (gamepad2.dpad_right) {
                alignOn = false;
            }

            // Switch which alliance's tags are tracked.
            checkAllianceButtons();

            telemetry.addData("TURRET MODE", alignOn ? "AUTO (Limelight)" : "MANUAL (sticks)");
            telemetry.addData("INTAKE SPEED", intakeHighSpeed ? "85% (BOOST)" : "80% (BASE)");
            telemetry.addData("ALLIANCE", allianceName() + " (tags " + tagRangeText() + ")");

            LLResult result = limelight.getLatestResult();

            if (alignOn) {
                // ---------------- Auto-align ----------------
                pollenAligner.update(result, telemetry, "Pollen");
                // nectarAligner.update(result, telemetry, "Nectar");
            } else {
                pollenAligner.resetTimer();
                // nectarAligner.resetTimer();

                double joystick = (Math.abs(gamepad2.right_stick_x) > JOYSTICK_DEADZONE)
                        ? gamepad2.right_stick_x
                        : gamepad2.left_stick_x;

                double pollenStick = POLLEN_STICK_SIGN * joystick;

                double pollenNewPosition = manualTurretControl(
                        pollenStick,
                        pollenAligner.getPosition()
                );

                pollenAligner.setManualPosition(pollenNewPosition);
                // nectarAligner.setManualPosition(nectarNewPosition);

                // Debug information
                telemetry.addData("Manual Joystick", joystick);
                telemetry.addData("Pollen Command", pollenNewPosition);
                telemetry.addData("Pollen Servo", pollenAligner.getPosition());
            }

            // ---------------- Telemetry ----------------
            telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
            telemetry.addData("Pollen vel", pollenTurret.getVelocity());
            telemetry.addData("Nectar vel", nectarTurret.getVelocity());
            telemetry.addData("Feeder power", feeder.getPower());
            telemetry.addData("Flower", isFlowerUp ? "UP" : "DOWN");
            telemetry.addData("Flower 1 position", flowerServo.getPosition());
            telemetry.addData("Flower 2 position", flowerServo2.getPosition());

            telemetry.addData("Pollen servo position", pollenAligner.getPosition());
            // telemetry.addData("Nectar servo position", nectarAligner.getPosition());
            telemetry.addData("Pollen alignment error", pollenAligner.getLastError());
            // telemetry.addData("Nectar alignment error", nectarAligner.getLastError());
            telemetry.addData("Tags seen",
                    (result != null && result.getFiducialResults() != null) ? result.getFiducialResults().size() : 0);

            telemetry.update();
        }

        // ---------------- Shutdown ----------------
        pollenTurret.setVelocity(0);
        pollenTurret.setPower(0);
        nectarTurret.setVelocity(0);
        nectarTurret.setPower(0);

        feeder.setPower(0);
        intake.setPower(0);

        // Positional servos are not commanded to zero.

        pollenAligner.stop();
        // nectarAligner.stop();
        limelight.stop();
    }

    // ---------------- Alliance helpers ----------------

    // Gamepad 2 X = BLUE, Y = RED. Only does something when the alliance actually changes.
    private void checkAllianceButtons() {
        if (gamepad2.x && !blueAlliance) {
            blueAlliance = true;
            applyAlliance();
        } else if (gamepad2.y && blueAlliance) {
            blueAlliance = false;
            applyAlliance();
        }
    }

    // Sends the current alliance's tag range to both aligners.
    private void applyAlliance() {
        int minTagId = blueAlliance ? 38 : 30;
        int maxTagId = blueAlliance ? 45 : 37;

        pollenAligner.setTargetTagRange(minTagId, maxTagId);
        // nectarAligner.setTargetTagRange(minTagId, maxTagId);

        // Clear old PD history so the switch doesn't cause a jump.
        pollenAligner.resetTimer();
        // nectarAligner.resetTimer();
    }

    private String allianceName() {
        return blueAlliance ? "BLUE" : "RED";
    }

    private String tagRangeText() {
        return blueAlliance ? "38 - 45" : "30 - 37";
    }

    /*
     * Self-contained Limelight PD controller.
     * It filters AprilTags by alliance, groups them into four-tag clusters,
     * and uses the average horizontal angle of the strongest visible cluster.
     * Also supports direct manual positioning of the servo.
     */
    private static class TurretLimelightCluster {

        private Servo turretServo;

        // PD gains
        private double kP = 0.0015;
        private double kD = 0.00003;

        private final double goalX = 0;
        private double lastError = 0;
        private final double angleTolerance = 0.7;
        private static final double MAX_STEP = 0.008;

        private final double minPosition = 0.0;
        private final double maxPosition = 1.0;
        private double currentPosition = 0.3;
        private double power = 0;
        private double offset = 0;

        private boolean firstRun = true;
        private double lastTimestamp = -1;
        private final ElapsedTime timer = new ElapsedTime();

        // BIOBUZZ tag layout:
        // Red: 30-37; Blue: 38-45.
        // Cluster 0: 30-33, cluster 1: 34-37,
        // cluster 2: 38-41, cluster 3: 42-45.
        private static final int FIRST_TAG_ID = 30;
        private static final int TAGS_PER_CLUSTER = 4;
        private static final int NUM_CLUSTERS = 4;
        private static final int MIN_TAGS_IN_CLUSTER = 2;

        private int minTagId = -1;
        private int maxTagId = -1;

        public double getPosition() {
            return currentPosition;
        }

        public double getLastError() {
            return lastError;
        }

        public void init(HardwareMap hwMap,
                         String servoName, double startPos) {

            turretServo = hwMap.get(Servo.class, servoName);

            currentPosition = Range.clip(
                    startPos, minPosition, maxPosition
            );

            // Do not command physical servo during INIT. Position is commanded after START.
        }

        // Jump the servo straight to a position (kept inside the limits)
        // and clear the PD history so tracking restarts cleanly.
        public void moveTo(double position) {
            currentPosition = Range.clip(position, minPosition, maxPosition);
            turretServo.setPosition(currentPosition);
            resetTimer();
        }

        // Updates the servo without touching the PD timer, so it is safe to call every loop.
        public void setManualPosition(double position) {
            currentPosition = Range.clip(position, minPosition, maxPosition);
            turretServo.setPosition(currentPosition);
        }

        public void setTargetTagRange(int min, int max) {
            minTagId = min;
            maxTagId = max;
        }

        public void setkP(double newkP) {
            kP = newkP;
        }

        public double getkP() {
            return kP;
        }

        public void setkD(double newkD) {
            kD = newkD;
        }

        public double getkD() {
            return kD;
        }

        public void setOffset(double newOffset) {
            offset = newOffset;
        }

        public void resetTimer() {
            timer.reset();
            lastError = 0;
            firstRun = true;
            lastTimestamp = -1;
        }

        public void update(LLResult result, Telemetry telemetry, String name) {
            if (result == null || !result.isValid() || result.getFiducialResults() == null) {
                firstRun = true;
                return;
            }

            double tx;

            // If no range is configured, use Limelight's primary target.
            if (minTagId < 0) {
                tx = result.getTx();
            } else {
                double[] sumTx = new double[NUM_CLUSTERS];
                double[] sumArea = new double[NUM_CLUSTERS];
                int[] count = new int[NUM_CLUSTERS];

                for (LLResultTypes.FiducialResult fiducial
                        : result.getFiducialResults()) {

                    int id = fiducial.getFiducialId();

                    if (id < minTagId || id > maxTagId) {
                        continue;
                    }

                    int cluster = (id - FIRST_TAG_ID) / TAGS_PER_CLUSTER;

                    if (cluster < 0 || cluster >= NUM_CLUSTERS) {
                        continue;
                    }

                    sumTx[cluster] += fiducial.getTargetXDegrees();
                    sumArea[cluster] += fiducial.getTargetArea();
                    count[cluster]++;
                }

                // Select the cluster with the most visible tags.
                // If tied, select the cluster with the larger total target area.
                int best = -1;

                for (int c = 0; c < NUM_CLUSTERS; c++) {
                    if (count[c] == 0) {
                        continue;
                    }

                    if (best < 0
                            || count[c] > count[best]
                            || (count[c] == count[best]
                            && sumArea[c] > sumArea[best])) {
                        best = c;
                    }
                }

                // Require at least two tags in the selected cluster.
                if (best < 0 || count[best] < MIN_TAGS_IN_CLUSTER) {
                    firstRun = true;
                    return;
                }

                tx = sumTx[best] / count[best];
                telemetry.addData(name + " Cluster",
                        best + " (" + count[best] + " tags)");
            }

            // Do not process the same Limelight frame more than once.
            double timestamp = result.getTimestamp();

            if (timestamp == lastTimestamp) {
                return;
            }

            lastTimestamp = timestamp;

            double deltaTime = timer.seconds();
            timer.reset();

            // ---------------- PD controller ----------------
            double adjustedTx = tx + offset;
            double error = goalX - adjustedTx;

            double pTerm = error * kP;
            double dTerm = 0;

            if (!firstRun && deltaTime > 0) {
                dTerm = ((error - lastError) / deltaTime) * kD;
            }

            lastError = error;
            firstRun = false;

            if (Math.abs(error) < angleTolerance) {
                power = 0;
            } else {
                power = Range.clip(pTerm + dTerm, -MAX_STEP, MAX_STEP);
            }

            // Keep the servo command inside its configured position limits.
            currentPosition = Range.clip(
                    currentPosition + power,
                    minPosition,
                    maxPosition
            );

            turretServo.setPosition(currentPosition);

            telemetry.addData(name + " Error", error);
            telemetry.addData(name + " P Term", pTerm);
            telemetry.addData(name + " D Term", dTerm);
            telemetry.addData(name + " Power", power);
            telemetry.addData(name + " Servo Position", currentPosition);
            telemetry.addData(name + " Delta Time", deltaTime);
        }

        public void stop() {
            // No additional resources are owned by this controller.
        }
    }
}