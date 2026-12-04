package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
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

@TeleOp(name = "Qualifier TeleOp 1 (Auto Align)", group = "Qualifier")
public class QualifierTeleOp1AutoAlign extends LinearOpMode {

    // Starting alliance. Can be switched with buttons during INIT or the match:
    //   Gamepad 2 X = BLUE tags (38-45)
    //   Gamepad 2 Y = RED tags  (30-37)
    private boolean blueAlliance = true;

    // ---------------- Drive constants ----------------
    private static final double NORMAL_SPEED = 0.5;
    private static final double TURBO_SPEED = 1.0;
    private static final double STRAFE_CORRECTION = 1.1;
    private static final boolean INVERT_ALL_DRIVE = false;

    // ---------------- Turret constants ----------------
    private static final double POLLEN_TARGET_VELOCITY = 1300;
    private static final double NECTAR_TARGET_VELOCITY = 1550;
    private static final double POLLEN_MAX_VELOCITY = 2800;
    private static final double NECTAR_MAX_VELOCITY = 2800;

    // ---------------- Auto-align constants ----------------
    private static final double POLLEN_FORWARD = 1.0;
    private static final double NECTAR_FORWARD = 0.7;

    // ---------------- Hardware ----------------
    private DcMotor frontLeftMotor;
    private DcMotor backLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor backRightMotor;

    private DcMotor intake;
    private DcMotorEx feeder;
    private DcMotorEx pollenTurret;
    private DcMotorEx nectarTurret;

    private Servo pollenServo;
    private Servo nectarServo;
    private CRServo flowerServo;
    private CRServo flowerServo2;

    private IMU imu;
    private Limelight3A limelight;

    // Both turret aligners use the same Limelight result, but control separate servos.
    private final TurretLimelightCluster pollenAligner = new TurretLimelightCluster();
    private final TurretLimelightCluster nectarAligner = new TurretLimelightCluster();

    // ---------------- State ----------------
    private double polTargetVel = POLLEN_TARGET_VELOCITY;
    private double necTargetVel = NECTAR_TARGET_VELOCITY;

    // Non-blocking flower timer (Default UP at start)
    private final ElapsedTime flowerTimer = new ElapsedTime();
    private boolean flowerRunning = false;
    private boolean isFlowerUp = true;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    // Intake speed boost state (Base: 80%, Boost: 85%)
    private boolean intakeHighSpeed = false;
    private boolean lastOptions = false;

    // Servo 360° aiming state
    private static final double TURRET_RANGE_DEG = 360.0;
    private double pollenPos = POLLEN_FORWARD;
    private double nectarPos = NECTAR_FORWARD;

    // Auto-align starts OFF. Gamepad 2 D-pad LEFT turns it on;
    // RIGHT turns it off and re-centers both turrets.
    private boolean alignOn = false;

    private double aim(double x, double y, double current) {
        if (Math.hypot(x, y) < 0.5) return current; // stick released, hold position
        return Range.clip(0.5 + Math.toDegrees(Math.atan2(x, -y)) / TURRET_RANGE_DEG, 0.0, 1.0);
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

        pollenServo = hardwareMap.get(Servo.class, "ps");
        nectarServo = hardwareMap.get(Servo.class, "ns");
        flowerServo = hardwareMap.get(CRServo.class, "fs");
        flowerServo2 = hardwareMap.get(CRServo.class, "fs2");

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

        // ---------------- Turret setup ----------------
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

        // ---------------- Limelight auto-align setup ----------------
        pollenAligner.init(hardwareMap, "ps", POLLEN_FORWARD);
        nectarAligner.init(hardwareMap, "ns", NECTAR_FORWARD);

        // Pollen turret servo PD tuning
        pollenAligner.setkP(0.0015);
        pollenAligner.setkD(0.00003);

        // Nectar turret servo PD tuning
        nectarAligner.setkP(0.0010);
        nectarAligner.setkD(0.00003);

        pollenAligner.setOffset(0.0);
        nectarAligner.setOffset(0.0);

        applyAlliance();

        // Pipeline 0 must be configured as an AprilTag pipeline.
        limelight.pipelineSwitch(0);

        // ---------------- IMU setup ----------------
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.DOWN
        )));
        imu.resetYaw();

        // Apply holding power during INIT so mechanism stays UP before match start
        if (isFlowerUp) {
            flowerServo.setPower(0.25);
            flowerServo2.setPower(0.25);
        }

        // Init loop: lets you pick the alliance before pressing START.
        while (!isStarted() && !isStopRequested()) {
            checkAllianceButtons();

            if (isFlowerUp) {
                flowerServo.setPower(0.25);
                flowerServo2.setPower(0.25);
            }

            telemetry.addLine("Ready.");
            telemetry.addData("ALLIANCE", allianceName());
            telemetry.addData("Auto-align tags", tagRangeText());
            telemetry.addLine("Gamepad 2 X: BLUE   |   Gamepad 2 Y: RED");
            telemetry.addLine("Gamepad 2 D-pad LEFT: Auto-align ON");
            telemetry.addLine("Gamepad 2 D-pad RIGHT: Auto-align OFF + center turrets");
            telemetry.update();

            sleep(20);
        }

        waitForStart();
        if (isStopRequested()) return;

        double headingOffset =
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // Turret servos move to their forward (center) positions only after START.
//        pollenAligner.moveTo(POLLEN_FORWARD);
//        nectarAligner.moveTo(NECTAR_FORWARD);
        limelight.start();

        while (opModeIsActive()) {

            // ---------------- Field-centric drive ----------------
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double rawYaw =
                    imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // Toggle Intake Speed (Base 80% vs Boost 85%) on Gamepad 1 Options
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

            // ---------------- Turret velocity control ----------------
            if (gamepad2.a) {
                pollenTurret.setVelocity(polTargetVel);
            } else if (Math.abs(intakePower) > 0.05) {
                pollenTurret.setVelocity(-200);
            } else {
                pollenTurret.setVelocity(0);
            }

            if (gamepad2.b) {
                nectarTurret.setVelocity(necTargetVel);
            } else if (Math.abs(intakePower) > 0.05) {
                nectarTurret.setVelocity(-200);
            } else {
                nectarTurret.setVelocity(0);
            }

            if (gamepad2.back) {
                pollenTurret.setVelocity(0);
                nectarTurret.setVelocity(0);
            }

            // ---------------- Simultaneous dual flower servos (Tap Trigger) ----------------
            boolean dpadUp = gamepad2.dpad_up;
            boolean dpadDown = gamepad2.dpad_down;

            if (dpadUp && !lastDpadUp) {
                flowerServo.setPower(1.0);
                flowerServo2.setPower(1.0);
                flowerTimer.reset();
                flowerRunning = true;
                isFlowerUp = true;
            } else if (dpadDown && !lastDpadDown) {
                flowerServo.setPower(-0.7);  // Moderate down power (moves down a little less)
                flowerServo2.setPower(-0.7); // Moderate down power (moves down a little less)
                flowerTimer.reset();
                flowerRunning = true;
                isFlowerUp = false;
            }

            lastDpadUp = dpadUp;
            lastDpadDown = dpadDown;

            int flowerDuration = isFlowerUp ? 400 : 220; // 400ms UP, 220ms DOWN

            if (flowerRunning && flowerTimer.milliseconds() >= flowerDuration) {
                flowerRunning = false;
            }

            if (!flowerRunning) {
                if (isFlowerUp) {
                    flowerServo.setPower(0.25);  // Increased holding power (0.25) to stay UP against gravity
                    flowerServo2.setPower(0.25);
                } else {
                    flowerServo.setPower(0.0);   // Complete stop when DOWN
                    flowerServo2.setPower(0.0);
                }
            }

            // ---------------- Feeder control ----------------
            double pollenVel = pollenTurret.getVelocity();
            double nectarVel = nectarTurret.getVelocity();

            boolean pollenOnTarget = gamepad2.a
                    && Math.abs(pollenVel - polTargetVel) <= polTargetVel * 0.05;

            boolean nectarOnTarget = gamepad2.b
                    && Math.abs(nectarVel - necTargetVel) <= necTargetVel * 0.05;

            boolean autoFeed = false;

            if (gamepad2.a && gamepad2.b) {
                autoFeed = pollenOnTarget && nectarOnTarget;
            } else if (gamepad2.a) {
                autoFeed = pollenOnTarget;
            } else if (gamepad2.b) {
                autoFeed = nectarOnTarget;
            }

            if (gamepad2.left_bumper) {
                feeder.setPower(1.0);
            } else if (gamepad2.right_bumper) {
                feeder.setPower(-0.65);
            } else if (autoFeed) {
                feeder.setPower(1.0);
            } else if (Math.abs(intakePower) > 0.05) {
                feeder.setPower(intakePower > 0 ? -0.85 : 0.85);
            } else {
                feeder.setPower(0.0);
            }

            // ---------------- Limelight auto-align ----------------
            if (gamepad2.dpad_left) {
                alignOn = true;
            } else if (gamepad2.dpad_right) {
                alignOn = false;

                // Send both turrets back to their forward (center) positions.
//                pollenAligner.moveTo(POLLEN_FORWARD);
//                nectarAligner.moveTo(NECTAR_FORWARD);
            }

            // Switch which alliance's tags are tracked.
            checkAllianceButtons();

            // Shown first so these never get pushed off the screen.
            telemetry.addData("AUTO-ALIGN", alignOn ? "ON" : "OFF");
            telemetry.addData("INTAKE SPEED", intakeHighSpeed ? "85% (BOOST)" : "80% (BASE)");
            telemetry.addData("ALLIANCE", allianceName() + " (tags " + tagRangeText() + ")");

            LLResult result = limelight.getLatestResult();

            if (alignOn) {
                pollenAligner.update(result, telemetry, "Pollen");
                nectarAligner.update(result, telemetry, "Nectar");
            } else {
                pollenAligner.resetTimer();
                nectarAligner.resetTimer();
            }

            // ---------------- Telemetry ----------------
            telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
            telemetry.addData("Pollen vel", pollenTurret.getVelocity());
            telemetry.addData("Nectar vel", nectarTurret.getVelocity());
            telemetry.addData("Feeder power", feeder.getPower());
            telemetry.addData("Flower 1 power", flowerServo.getPower());
            telemetry.addData("Flower 2 power", flowerServo2.getPower());

            telemetry.addData("Pollen servo position", pollenPos);
            telemetry.addData("Nectar servo position", nectarPos);
            telemetry.addData("Pollen alignment error", pollenAligner.getLastError());
            telemetry.addData("Nectar alignment error", nectarAligner.getLastError());
            telemetry.addData("Tags seen",
                    result != null ? result.getFiducialResults().size() : 0);

            telemetry.update();
        }

        // ---------------- Shutdown ----------------
        pollenTurret.setVelocity(0);
        pollenTurret.setPower(0);
        nectarTurret.setVelocity(0);
        nectarTurret.setPower(0);

        feeder.setPower(0);
        intake.setPower(0);
//        flowerServo.setPower(0);
//        flowerServo2.setPower(0);

        pollenAligner.stop();
        nectarAligner.stop();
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
        nectarAligner.setTargetTagRange(minTagId, maxTagId);

        // Clear old PD history so the switch doesn't cause a jump.
        pollenAligner.resetTimer();
        nectarAligner.resetTimer();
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

        private final double minPosition = 0.1;
        private final double maxPosition = 0.9;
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

            // Explicitly command the physical servo to its preset.
            turretServo.setPosition(currentPosition);
        }

        // Jump the servo straight to a position (kept inside the limits)
        // and clear the PD history so tracking restarts cleanly.
        public void moveTo(double position) {
            currentPosition = Range.clip(position, minPosition, maxPosition);
            turretServo.setPosition(currentPosition);
            resetTimer();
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
            if (result == null || !result.isValid()) {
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