package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Config
@TeleOp(name = "Qual 3 ODO AIM + BANGBANGCONTROLLER", group = "Qualifier")
public class Qualifier3SmartShotOdoNewBANGBANGCONTROLLER extends LinearOpMode {

    // Gamepad 2 X = BLUE tags (38-45), Gamepad 2 Y = RED tags (30-37)
    private boolean blueAlliance = true;

    // ---------------- Drive constants ----------------
    private static final double NORMAL_SPEED = 0.5;
    private static final double TURBO_SPEED = 1.0;
    private static final double STRAFE_CORRECTION = 1.1;
    private static final boolean INVERT_ALL_DRIVE = false;

    // ---------------- Flywheel: bang-bang + PF (tune in Dashboard) ----------------
    public static double POLLEN_TARGET_VELOCITY = 1650;   // ticks/s
    public static double NECTAR_TARGET_VELOCITY = 1475;
    public static double POLLEN_KF = 0.0004, POLLEN_KP = 0.001;
    public static double NECTAR_KF = 0.0004, NECTAR_KP = 0.001;
    public static double BANG_THRESHOLD = 100;            // full power if this far below target
    public static double FLY_REVERSE_POWER = -0.1;        // while intaking

    // ---------------- Turret servo constants ----------------
    private static final double POLLEN_FORWARD = 0.5;
    private static final double MANUAL_TURRET_SPEED = 0.05;
    private static final double JOYSTICK_DEADZONE = 0.10;
    private static final double POLLEN_STICK_SIGN = 1.0;
    private static final double NECTAR_STICK_SIGN = 1.0;

    // ---------------- Odometry aiming (inches, same coordinates as autos) ----------------
    public static double BLUE_HIVE_A_X = -1.5;
    public static double BLUE_HIVE_A_Y = 16.3;
    public static double BLUE_HIVE_B_X = 27.5;
    public static double BLUE_HIVE_B_Y = 18.7;
    public static double RED_HIVE_A_X = -16.0;
    public static double RED_HIVE_A_Y = -13.0;
    public static double RED_HIVE_B_X = 20.0;
    public static double RED_HIVE_B_Y = -7.0;
    public static double HIVE_SWITCH_MARGIN = 6.0;

    // Shifts the odometry aim point sideways. + = left, as seen looking at the hive
    public static double AIM_LEFT_IN = 3.0;

    // 180 = turret middle points out the back of the robot
    public static double TURRET_MOUNT_ANGLE_DEG = 180.0;
    public static double SERVO_CENTER = 0.5;
    public static double SERVO_PER_RAD = 0.55;
    public static double SERVO_SIGN = 1.0;
    public static double SERVO_MIN = 0.0;
    public static double SERVO_MAX = 1.0;

    // Gamepad 1 Y reset pose (red mirrors Y)
    public static double RESET_X = 67.0;
    public static double RESET_Y = 40.0;
    public static double RESET_HEADING_DEG = 0.0;

    // Turret pivot offset from robot center: X forward(+), Y left(+)
    public static double TURRET_OFFSET_X = -5.5;
    public static double TURRET_OFFSET_Y = 3.0;

    // ---------------- Toe-in: each turret angles inward (negative = outward) ----------------
    public static double TOE_IN_DEG = 4.0;

    // ---------------- Limelight aiming ----------------
    public static double LL_CAMERA_ANGLE_DEG = 0.0;
    public static double LL_TX_SIGN = 1.0;
    public static double LL_OFFSET_DEG = -1.5;

    // Limelight trim on top of odometry (off while tuning AIM_LEFT_IN)
    public static boolean USE_LL_IN_ODO = false;
    public static double LL_TRIM_GAIN = 0.2;
    public static double LL_ODO_MAX_DIFF_DEG = 15.0;
    public static double LL_MAX_TRIM_DEG = 20.0;

    // ---------------- RGB light ----------------
    public static double LIGHT_AIMED = 0.500;       // green
    public static double LIGHT_NOT_AIMED = 0.277;   // red
    public static double LIGHT_OFF = 0.0;
    public static boolean LIGHT_SHOWS_TAGS = true;
    public static double LIGHT_TAG_HOLD_SEC = 0.2;
    public static double AIMED_SETTLE_SEC = 0.25;
    public static double AIMED_SETTLE_TOLERANCE = 0.01;

    // ---------------- Limelight drift correction (Kalman filter) ----------------
    public static boolean CAMERA_CORRECTION = false;
    public static boolean HOLD_NECTAR = false;      // only used if NECTAR_MANUAL = false
    public static double NECTAR_CAMERA_POSITION = 0.0;

    // ---------------- Nectar turret (carries the Limelight) ----------------
    public static boolean NECTAR_MANUAL = true;
    public static double NECTAR_START_POSITION = 0.5;
    public static double NECTAR_SERVO_CENTER = 0.5;
    public static double NECTAR_SERVO_PER_RAD = 0.55;
    public static double NECTAR_SERVO_SIGN = 1.0;
    public static double NECTAR_SERVO_MIN = 0.0;
    public static double NECTAR_SERVO_MAX = 1.0;
    public static double CAMERA_SETTLE_SEC = 0.3;

    public static double MODEL_VARIANCE = 0.004;
    public static double CAMERA_VARIANCE = 2.0;
    public static int STABLE_FRAMES_NEEDED = 3;
    public static double STABLE_DISTANCE = 6.0;
    public static double MAX_TAG_PITCH_DEG = 5.0;

    // ---------------- Flower servo presets ----------------
    private static final double FLOWER1_UP = 0.80;
    private static final double FLOWER1_DOWN = 0.3;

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
    private Servo nectarServo;
    private Servo light;

    private IMU imu;
    private Limelight3A limelight;
    private PinpointLocalizer localizer;
    private VoltageSensor voltageSensor;

    private final TurretLimelightCluster pollenAligner = new TurretLimelightCluster();

    // ---------------- State ----------------
    private double pollenFlyTarget = 0;
    private double nectarFlyTarget = 0;

    private boolean isFlowerUp = true;
    private double flowerServoPos = FLOWER1_UP;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;

    private final ElapsedTime autoFeedTimer = new ElapsedTime();
    private static final double AUTO_FEED_DURATION = 1.5;
    private boolean autoFeedActive = false;
    private boolean lastTargetReached = false;

    private boolean intakeHighSpeed = false;
    private boolean lastOptions = false;

    private enum TurretMode { MANUAL, ODOMETRY, LIMELIGHT }
    private TurretMode turretMode = TurretMode.MANUAL;
    private boolean lastResetPose = false;
    private boolean targetingHiveA = true;
    private double lastTurretAngleDeg = 0;

    private double llTrimDeg = 0;
    private double llOdoLastTimestamp = -1;
    private boolean llOdoUsedThisFrame = false;

    private final ElapsedTime aimSettleTimer = new ElapsedTime();
    private double lastAimTarget = -1;
    private final ElapsedTime tagSeenTimer = new ElapsedTime();

    private double nectarPos = 0.0;
    private final ElapsedTime nectarMovedTimer = new ElapsedTime();
    private boolean tagsEverSeen = false;
    private double nectarSettleRef = 0.0;

    private double varianceX = MODEL_VARIANCE;
    private double varianceY = MODEL_VARIANCE;
    private int stableFrames = 0;
    private boolean hasLastCamPose = false;
    private double lastCamX = 0, lastCamY = 0;
    private double lastLimelightTimestamp = -1;

    // Gamepad 2 RIGHT trigger = pollen, LEFT trigger = nectar, BACK = cancel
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
        return Range.clip(currentPosition + joystick * MANUAL_TURRET_SPEED, SERVO_MIN, SERVO_MAX);
    }

    // ---------------- Flywheel control ----------------
    private double flywheelPower(double target, double velocity, double kF, double kP) {
        if (target == 0) return 0;
        if (target < 0) return FLY_REVERSE_POWER;

        double error = target - velocity;
        if (error > BANG_THRESHOLD) return 1.0;                // bang-bang

        double ff = kF * target * 12.0 / voltageSensor.getVoltage();
        return Range.clip(ff + kP * error, 0, 1);              // PF
    }

    private void updateFlywheels() {
        double pv = pollenTurret.getVelocity();
        double nv = nectarTurret.getVelocity();
        pollenTurret.setPower(flywheelPower(pollenFlyTarget, pv, POLLEN_KF, POLLEN_KP));
        nectarTurret.setPower(flywheelPower(nectarFlyTarget, nv, NECTAR_KF, NECTAR_KP));

        telemetry.addData("Pollen target", pollenFlyTarget);
        telemetry.addData("Pollen velocity", pv);
        telemetry.addData("Nectar target", nectarFlyTarget);
        telemetry.addData("Nectar velocity", nv);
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

        pollenFlyTarget = POLLEN_TARGET_VELOCITY;

        switch (pollenShot) {
            case SPIN_UP:
                feeder.setPower(0);
                double error = Math.abs(pollenTurret.getVelocity() - POLLEN_TARGET_VELOCITY);
                if (error <= POLLEN_TARGET_VELOCITY * 0.05 || pollenTimer.seconds() >= 1.5) {
                    setPollenShot(Shot.SHOOT);
                }
                break;
            case SHOOT:
                feeder.setPower(0.50);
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
        pollenFlyTarget = 0;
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

        nectarFlyTarget = NECTAR_TARGET_VELOCITY;

        switch (nectarShot) {
            case SPIN_UP:
                feeder.setPower(0);
                double error = Math.abs(nectarTurret.getVelocity() - NECTAR_TARGET_VELOCITY);
                if (error <= NECTAR_TARGET_VELOCITY * 0.05 || nectarTimer.seconds() >= 1.5) {
                    setNectarShot(Shot.SHOOT);
                }
                break;
            case SHOOT:
                feeder.setPower(0.50);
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
        nectarFlyTarget = 0;
    }

    @Override
    public void runOpMode() throws InterruptedException {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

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
        nectarServo = hardwareMap.get(Servo.class, "ns");
        light = hardwareMap.get(Servo.class, "light");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        localizer = new PinpointLocalizer(hardwareMap, MecanumDrive.PARAMS.inPerTick, PoseStorage.currentPose);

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

        // ---------------- Flywheel motor setup ----------------
        pollenTurret.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx fly : new DcMotorEx[]{pollenTurret, nectarTurret}) {
            fly.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            fly.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            fly.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // ---------------- Turret servo / Limelight setup ----------------
        pollenAligner.init(hardwareMap, "ps", POLLEN_FORWARD);
        pollenAligner.setkP(0.0015);
        pollenAligner.setkD(0.00003);
        pollenAligner.setOffset(0.0);

        applyAlliance();

        limelight.pipelineSwitch(0);

        isFlowerUp = true;

        // ---------------- IMU setup ----------------
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.DOWN
        )));
        imu.resetYaw();

        while (!isStarted() && !isStopRequested()) {
            checkAllianceButtons();

            telemetry.addLine("Ready.");
            telemetry.addData("ALLIANCE", allianceName());
            telemetry.addData("Auto-align tags", tagRangeText());
            telemetry.addData("Start pose (from auto)", formatPose(PoseStorage.currentPose));
            telemetry.addData("FLOWER", "UP");
            telemetry.addLine("Gamepad 2 X: BLUE   |   Gamepad 2 Y: RED");
            telemetry.addLine("Gamepad 2 D-pad LEFT: Turret AUTO (odometry)");
            telemetry.addLine("Gamepad 2 LEFT STICK press: Turret AUTO (Limelight)");
            telemetry.addLine("Gamepad 2 D-pad RIGHT: Turret MANUAL");
            telemetry.addLine("Gamepad 1 Y: reset pose to known spot");
            telemetry.addLine("Left stick X: Pollen   |   Right stick X: Nectar");
            telemetry.update();

            sleep(20);
        }

        waitForStart();
        if (isStopRequested()) return;

        flowerServo.setPosition(FLOWER1_UP);

        double headingOffset =
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        limelight.start();

        nectarPos = NECTAR_START_POSITION;
        nectarMovedTimer.reset();

        while (opModeIsActive()) {

            // ---------------- Nectar turret: Gamepad 2 right stick X ----------------
            if (NECTAR_MANUAL) {
                double nectarStick = gamepad2.right_stick_x;
                if (turretMode != TurretMode.ODOMETRY && Math.abs(nectarStick) >= JOYSTICK_DEADZONE) {
                    double newPos = Range.clip(
                            nectarPos + NECTAR_STICK_SIGN * nectarStick * MANUAL_TURRET_SPEED,
                            NECTAR_SERVO_MIN, NECTAR_SERVO_MAX);
                    if (newPos != nectarPos) {
                        nectarPos = newPos;
                        nectarMovedTimer.reset();
                    }
                }
                nectarServo.setPosition(nectarPos);
            } else if (HOLD_NECTAR) {
                nectarServo.setPosition(NECTAR_CAMERA_POSITION);
            }

            // ---------------- Localization ----------------
            localizer.update();

            boolean resetPressed = gamepad1.y;
            if (resetPressed && !lastResetPose) {
                double resetY = blueAlliance ? RESET_Y : -RESET_Y;
                localizer.setPose(new Pose2d(new Vector2d(RESET_X, resetY), Math.toRadians(RESET_HEADING_DEG)));
                llTrimDeg = 0;
            }
            lastResetPose = resetPressed;

            Pose2d pose = localizer.getPose();

            // ---------------- Field-centric drive ----------------
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;

            double rawYaw =
                    imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            boolean optionsPressed = gamepad1.options;
            if (optionsPressed && !lastOptions) {
                intakeHighSpeed = !intakeHighSpeed;
            }
            lastOptions = optionsPressed;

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

            // ---------------- Flywheel targets ----------------
            if (!pollenShooting) {
                if (gamepad2.a) pollenFlyTarget = POLLEN_TARGET_VELOCITY;
                else if (Math.abs(intakePower) > 0.05) pollenFlyTarget = -200;
                else pollenFlyTarget = 0;
            }
            if (!nectarShooting) {
                if (gamepad2.b) nectarFlyTarget = NECTAR_TARGET_VELOCITY;
                else if (Math.abs(intakePower) > 0.05) nectarFlyTarget = -200;
                else nectarFlyTarget = 0;
            }
            if (gamepad2.back) {
                pollenFlyTarget = 0;
                nectarFlyTarget = 0;
            }
            updateFlywheels();

            // ---------------- Flower servo ----------------
            boolean dpadUp = gamepad2.dpad_up;
            boolean dpadDown = gamepad2.dpad_down;

            if (dpadUp && !lastDpadUp) {
                isFlowerUp = true;
                flowerServoPos = FLOWER1_UP;
            } else if (dpadDown && !lastDpadDown) {
                isFlowerUp = false;
                flowerServoPos = FLOWER1_DOWN;
            }

            double flowerStick = gamepad2.left_stick_x;
            if (Math.abs(flowerStick) >= 0.10) {
                flowerServoPos += flowerStick * 0.02;
                flowerServoPos = Range.clip(flowerServoPos, 0.0, 1.0);
            }

            flowerServo.setPosition(flowerServoPos);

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

            if (targetReached && !lastTargetReached) {
                autoFeedTimer.reset();
                autoFeedActive = true;
            }
            lastTargetReached = targetReached;

            if (autoFeedActive && autoFeedTimer.seconds() >= AUTO_FEED_DURATION) {
                autoFeedActive = false;
            }

            if (shooting) {
                autoFeedActive = false;
            } else if (gamepad2.left_bumper) {
                feeder.setPower(1.0);
            } else if (gamepad2.right_bumper) {
                feeder.setPower(-0.25);
            } else if (autoFeedActive || targetReached) {
                feeder.setPower(0.75);
            } else if (Math.abs(intakePower) > 0.05) {
                feeder.setPower(intakePower > 0 ? -0.65 : 0.65);
            } else {
                feeder.setPower(0.0);
            }

            // ---------------- Turret mode switch ----------------
            if (gamepad2.dpad_left) {
                turretMode = TurretMode.ODOMETRY;
            } else if (gamepad2.dpad_right) {
                turretMode = TurretMode.MANUAL;
            } else if (gamepad2.left_stick_button) {
                turretMode = TurretMode.LIMELIGHT;
            }

            checkAllianceButtons();

            telemetry.addData("TURRET MODE", turretMode);
            telemetry.addData("SERVO_CENTER (straight back)", "%.3f", SERVO_CENTER);
            telemetry.addData("INTAKE SPEED", intakeHighSpeed ? "85% (BOOST)" : "80% (BASE)");
            telemetry.addData("ALLIANCE", allianceName() + " (tags " + tagRangeText() + ")");

            LLResult result = limelight.getLatestResult();

            if (CAMERA_CORRECTION) {
                pose = correctWithCamera(result, pose);
            }

            chooseHive(pose);

            boolean aimed = false;

            if (turretMode == TurretMode.ODOMETRY) {
                // ---------------- Odometry aim (+ Limelight trim) ----------------
                double odoAngleDeg = Math.toDegrees(odoTurretAngle(pose));

                llOdoUsedThisFrame = false;
                if (USE_LL_IN_ODO && cameraSteady() && result != null
                        && result.getTimestamp() != llOdoLastTimestamp) {
                    Double tx = pollenAligner.bestClusterTx(result);
                    if (tx != null) {
                        llOdoLastTimestamp = result.getTimestamp();
                        double llAngleDeg = cameraDirDeg() - LL_TX_SIGN * tx + LL_OFFSET_DEG;
                        double diff = llAngleDeg - odoAngleDeg;
                        if (Math.abs(diff - llTrimDeg) <= LL_ODO_MAX_DIFF_DEG) {
                            llTrimDeg += LL_TRIM_GAIN * (diff - llTrimDeg);
                            llTrimDeg = Range.clip(llTrimDeg, -LL_MAX_TRIM_DEG, LL_MAX_TRIM_DEG);
                            llOdoUsedThisFrame = true;
                        }
                        telemetry.addData("LL angle vs odo (deg)", "%.1f vs %.1f", llAngleDeg, odoAngleDeg);
                    }
                }

                double aimAngleDeg = odoAngleDeg + llTrimDeg;
                lastTurretAngleDeg = aimAngleDeg;
                double rawTarget = SERVO_CENTER + SERVO_SIGN * Math.toRadians(aimAngleDeg + TOE_IN_DEG) * SERVO_PER_RAD;
                double target = Range.clip(rawTarget, SERVO_MIN, SERVO_MAX);
                pollenAligner.setManualPosition(target);

                if (NECTAR_MANUAL) {
                    double nectarTarget = Range.clip(
                            NECTAR_SERVO_CENTER + NECTAR_SERVO_SIGN * Math.toRadians(aimAngleDeg - TOE_IN_DEG) * NECTAR_SERVO_PER_RAD,
                            NECTAR_SERVO_MIN, NECTAR_SERVO_MAX);
                    nectarPos = nectarTarget;
                    nectarServo.setPosition(nectarPos);
                    if (Math.abs(nectarPos - nectarSettleRef) > AIMED_SETTLE_TOLERANCE) {
                        nectarMovedTimer.reset();
                        nectarSettleRef = nectarPos;
                    }
                }

                boolean inRange = rawTarget >= SERVO_MIN && rawTarget <= SERVO_MAX;
                if (lastAimTarget < 0 || Math.abs(target - lastAimTarget) > AIMED_SETTLE_TOLERANCE) {
                    aimSettleTimer.reset();
                    lastAimTarget = target;
                }
                aimed = inRange && aimSettleTimer.seconds() >= AIMED_SETTLE_SEC;

                telemetry.addData("Odo turret target", "%.3f", target);
                telemetry.addData("LL trim (deg)", "%.1f%s", llTrimDeg, llOdoUsedThisFrame ? "  (camera)" : "");
                if (!inRange) telemetry.addLine("ODO: HIVE OUT OF TURRET RANGE - turn the robot");
                telemetry.addData("Odo turret angle (deg)", "%.1f", lastTurretAngleDeg);
                telemetry.addData("Odo hive (x, y)", "%.1f, %.1f", hiveX(), hiveY());
            } else if (turretMode == TurretMode.LIMELIGHT) {
                // ---------------- Limelight aim ----------------
                Double tx = pollenAligner.bestClusterTx(result);
                if (tx != null) {
                    double angleDeg = cameraDirDeg() - LL_TX_SIGN * tx + LL_OFFSET_DEG + TOE_IN_DEG;
                    double target = Range.clip(
                            SERVO_CENTER + SERVO_SIGN * Math.toRadians(angleDeg) * SERVO_PER_RAD,
                            SERVO_MIN, SERVO_MAX);
                    pollenAligner.setManualPosition(target);
                    telemetry.addData("LL tx (deg)", "%.1f", tx);
                    telemetry.addData("LL pollen angle (deg)", "%.1f", angleDeg);
                    telemetry.addData("LL pollen target", "%.3f", target);
                } else {
                    telemetry.addLine("LL: no tag cluster - holding turret");
                }
            } else {
                pollenAligner.resetTimer();

                double joystick = NECTAR_MANUAL
                        ? gamepad2.left_stick_x
                        : ((Math.abs(gamepad2.right_stick_x) > JOYSTICK_DEADZONE)
                           ? gamepad2.right_stick_x
                           : gamepad2.left_stick_x);

                double pollenNewPosition = manualTurretControl(
                        POLLEN_STICK_SIGN * joystick,
                        pollenAligner.getPosition()
                );

                pollenAligner.setManualPosition(pollenNewPosition);

                telemetry.addData("Manual Joystick", joystick);
                telemetry.addData("Pollen Command", pollenNewPosition);
                telemetry.addData("Pollen Servo", pollenAligner.getPosition());
            }

            if (NECTAR_MANUAL) {
                telemetry.addData("Nectar servo", "%.3f  (camera %.1f deg from straight back)",
                        nectarPos, cameraDirDeg());
            }

            // ---------------- Light ----------------
            if (turretMode != TurretMode.ODOMETRY) {
                lastAimTarget = -1;
            }

            if (pollenAligner.bestClusterTx(result) != null) {
                tagSeenTimer.reset();
                tagsEverSeen = true;
            }
            boolean seesTags = tagsEverSeen && tagSeenTimer.seconds() <= LIGHT_TAG_HOLD_SEC;

            if (LIGHT_SHOWS_TAGS) {
                light.setPosition(seesTags ? LIGHT_AIMED : LIGHT_NOT_AIMED);
            } else if (turretMode == TurretMode.ODOMETRY) {
                light.setPosition(aimed ? LIGHT_AIMED : LIGHT_NOT_AIMED);
            } else {
                light.setPosition(LIGHT_OFF);
            }
            telemetry.addData("LIGHT", LIGHT_SHOWS_TAGS
                    ? (seesTags ? "GREEN (sees hive tags)" : "red (no hive tags)")
                    : (aimed ? "GREEN (aimed)" : "red / off"));

            // ---------------- Telemetry ----------------
            telemetry.addData("Pose", formatPose(pose));
            telemetry.addData("Target hive", targetingHiveA ? "A" : "B");
            telemetry.addData("Distance to hive (in)", "%.1f", distanceToHive(pose));
            telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
            telemetry.addData("Feeder power", feeder.getPower());
            telemetry.addData("Flower", isFlowerUp ? "UP" : "DOWN");
            telemetry.addData("Flower position", flowerServo.getPosition());
            telemetry.addData("Pollen servo position", pollenAligner.getPosition());
            telemetry.addData("Pollen alignment error", pollenAligner.getLastError());
            telemetry.addData("Tags seen",
                    (result != null && result.getFiducialResults() != null) ? result.getFiducialResults().size() : 0);

            telemetry.update();
        }

        // ---------------- Shutdown ----------------
        pollenTurret.setPower(0);
        nectarTurret.setPower(0);
        feeder.setPower(0);
        intake.setPower(0);

        pollenAligner.stop();
        limelight.stop();
    }

    // ---------------- Odometry aiming ----------------
    private void chooseHive(Pose2d pose) {
        double ax = blueAlliance ? BLUE_HIVE_A_X : RED_HIVE_A_X;
        double ay = blueAlliance ? BLUE_HIVE_A_Y : RED_HIVE_A_Y;
        double bx = blueAlliance ? BLUE_HIVE_B_X : RED_HIVE_B_X;
        double by = blueAlliance ? BLUE_HIVE_B_Y : RED_HIVE_B_Y;

        double distA = Math.hypot(ax - pose.position.x, ay - pose.position.y);
        double distB = Math.hypot(bx - pose.position.x, by - pose.position.y);

        if (targetingHiveA && distB < distA - HIVE_SWITCH_MARGIN) {
            targetingHiveA = false;
        } else if (!targetingHiveA && distA < distB - HIVE_SWITCH_MARGIN) {
            targetingHiveA = true;
        }
    }

    private double hiveX() {
        if (blueAlliance) return targetingHiveA ? BLUE_HIVE_A_X : BLUE_HIVE_B_X;
        return targetingHiveA ? RED_HIVE_A_X : RED_HIVE_B_X;
    }

    private double hiveY() {
        if (blueAlliance) return targetingHiveA ? BLUE_HIVE_A_Y : BLUE_HIVE_B_Y;
        return targetingHiveA ? RED_HIVE_A_Y : RED_HIVE_B_Y;
    }

    private Vector2d turretFieldPosition(Pose2d pose) {
        double h = pose.heading.toDouble();
        double x = pose.position.x + TURRET_OFFSET_X * Math.cos(h) - TURRET_OFFSET_Y * Math.sin(h);
        double y = pose.position.y + TURRET_OFFSET_X * Math.sin(h) + TURRET_OFFSET_Y * Math.cos(h);
        return new Vector2d(x, y);
    }

    // Radians from straight back to the aim point. + = toward robot's right.
    private double odoTurretAngle(Pose2d pose) {
        Vector2d turret = turretFieldPosition(pose);
        double toHive = Math.atan2(hiveY() - turret.y, hiveX() - turret.x);

        double aimX = hiveX() - AIM_LEFT_IN * Math.sin(toHive);
        double aimY = hiveY() + AIM_LEFT_IN * Math.cos(toHive);

        double fieldAngle = Math.atan2(aimY - turret.y, aimX - turret.x);
        return AngleUnit.normalizeRadians(
                fieldAngle - pose.heading.toDouble() - Math.toRadians(TURRET_MOUNT_ANGLE_DEG));
    }

    private double cameraDirDeg() {
        double nectarDeg = 0.0;
        if (NECTAR_MANUAL) {
            nectarDeg = Math.toDegrees((nectarPos - NECTAR_SERVO_CENTER)
                    / (NECTAR_SERVO_SIGN * NECTAR_SERVO_PER_RAD));
        }
        return nectarDeg + LL_CAMERA_ANGLE_DEG;
    }

    private boolean cameraSteady() {
        return !NECTAR_MANUAL || nectarMovedTimer.seconds() >= CAMERA_SETTLE_SEC;
    }

    private double distanceToHive(Pose2d pose) {
        Vector2d turret = turretFieldPosition(pose);
        return Math.hypot(hiveX() - turret.x, hiveY() - turret.y);
    }

    // Limelight drift correction (based on team FRITES). Corrects X and Y only.
    private Pose2d correctWithCamera(LLResult result, Pose2d pose) {
        varianceX += MODEL_VARIANCE;
        varianceY += MODEL_VARIANCE;

        if (result == null || !result.isValid() || result.getFiducialResults() == null) {
            stableFrames = 0;
            hasLastCamPose = false;
            return pose;
        }

        if (result.getTimestamp() == lastLimelightTimestamp) return pose;
        lastLimelightTimestamp = result.getTimestamp();

        double sumX = 0, sumY = 0;
        int count = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            org.firstinspires.ftc.robotcore.external.navigation.Pose3D p = tag.getRobotPoseFieldSpace();
            if (p == null) continue;
            if (Math.abs(p.getOrientation().getPitch(AngleUnit.DEGREES)) > MAX_TAG_PITCH_DEG) continue;
            sumX += p.getPosition().x * 39.3701;
            sumY += p.getPosition().y * 39.3701;
            count++;
        }
        if (count == 0) {
            stableFrames = 0;
            hasLastCamPose = false;
            return pose;
        }
        double camX = sumX / count;
        double camY = sumY / count;

        if (Math.abs(camX) > 72 || Math.abs(camY) > 72) {
            stableFrames = 0;
            hasLastCamPose = false;
            return pose;
        }

        if (hasLastCamPose && Math.hypot(camX - lastCamX, camY - lastCamY) <= STABLE_DISTANCE) {
            stableFrames++;
        } else {
            stableFrames = 1;
        }
        lastCamX = camX;
        lastCamY = camY;
        hasLastCamPose = true;

        telemetry.addData("Camera pose", "x=%.1f  y=%.1f", camX, camY);
        telemetry.addData("Camera stable frames", stableFrames);
        if (stableFrames < STABLE_FRAMES_NEEDED) return pose;

        double gainX = varianceX / (varianceX + CAMERA_VARIANCE);
        double gainY = varianceY / (varianceY + CAMERA_VARIANCE);

        double newX = pose.position.x + gainX * (camX - pose.position.x);
        double newY = pose.position.y + gainY * (camY - pose.position.y);

        varianceX *= (1 - gainX);
        varianceY *= (1 - gainY);

        telemetry.addData("Camera gain", "%.2f", gainX);

        Pose2d corrected = new Pose2d(new Vector2d(newX, newY), pose.heading.toDouble());
        localizer.setPose(corrected);
        return corrected;
    }

    private static String formatPose(Pose2d p) {
        return String.format("x=%.1f  y=%.1f  h=%.1f°",
                p.position.x, p.position.y, Math.toDegrees(p.heading.toDouble()));
    }

    // ---------------- Alliance helpers ----------------
    private void checkAllianceButtons() {
        if (gamepad2.x && !blueAlliance) {
            blueAlliance = true;
            applyAlliance();
        } else if (gamepad2.y && blueAlliance) {
            blueAlliance = false;
            applyAlliance();
        }
    }

    private void applyAlliance() {
        int minTagId = blueAlliance ? 38 : 30;
        int maxTagId = blueAlliance ? 45 : 37;
        pollenAligner.setTargetTagRange(minTagId, maxTagId);
        pollenAligner.resetTimer();
    }

    private String allianceName() {
        return blueAlliance ? "BLUE" : "RED";
    }

    private String tagRangeText() {
        return blueAlliance ? "38 - 45" : "30 - 37";
    }

    /*
     * Limelight PD controller. Filters AprilTags by alliance, groups them into
     * four-tag clusters and uses the average tx of the strongest cluster.
     */
    private static class TurretLimelightCluster {

        private Servo turretServo;

        private double kP = 0.0015;
        private double kD = 0.00003;

        private final double goalX = 0;
        private double lastError = 0;
        private final double angleTolerance = 0.7;
        private static final double MAX_STEP = 0.08;

        private final double minPosition = 0.0;
        private final double maxPosition = 1.0;
        private double currentPosition = 0.0;
        private double power = 0;
        private double offset = 0;

        private boolean firstRun = true;
        private double lastTimestamp = -1;
        private final ElapsedTime timer = new ElapsedTime();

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

        public void init(HardwareMap hwMap, String servoName, double startPos) {
            turretServo = hwMap.get(Servo.class, servoName);
            currentPosition = Range.clip(startPos, minPosition, maxPosition);
        }

        public void moveTo(double position) {
            currentPosition = Range.clip(position, minPosition, maxPosition);
            turretServo.setPosition(currentPosition);
            resetTimer();
        }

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

            if (minTagId < 0) {
                tx = result.getTx();
            } else {
                Double clusterTx = bestClusterTx(result);
                if (clusterTx == null) {
                    firstRun = true;
                    return;
                }
                tx = clusterTx;
            }

            double timestamp = result.getTimestamp();
            if (timestamp == lastTimestamp) {
                return;
            }
            lastTimestamp = timestamp;

            double deltaTime = timer.seconds();
            timer.reset();

            double error = goalX - (tx + offset);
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

            currentPosition = Range.clip(currentPosition + power, minPosition, maxPosition);
            turretServo.setPosition(currentPosition);

            telemetry.addData(name + " Error", error);
            telemetry.addData(name + " P Term", pTerm);
            telemetry.addData(name + " D Term", dTerm);
            telemetry.addData(name + " Power", power);
            telemetry.addData(name + " Servo Position", currentPosition);
            telemetry.addData(name + " Delta Time", deltaTime);
        }

        // Average tx of the best visible cluster, or null if none has enough tags.
        public Double bestClusterTx(LLResult result) {
            if (result == null || !result.isValid() || result.getFiducialResults() == null) {
                return null;
            }
            double[] sumTx = new double[NUM_CLUSTERS];
            double[] sumArea = new double[NUM_CLUSTERS];
            int[] count = new int[NUM_CLUSTERS];

            for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
                int id = fiducial.getFiducialId();
                if (minTagId >= 0 && (id < minTagId || id > maxTagId)) continue;
                int cluster = (id - FIRST_TAG_ID) / TAGS_PER_CLUSTER;
                if (cluster < 0 || cluster >= NUM_CLUSTERS) continue;
                sumTx[cluster] += fiducial.getTargetXDegrees();
                sumArea[cluster] += fiducial.getTargetArea();
                count[cluster]++;
            }

            int best = -1;
            for (int c = 0; c < NUM_CLUSTERS; c++) {
                if (count[c] == 0) continue;
                if (best < 0 || count[c] > count[best]
                        || (count[c] == count[best] && sumArea[c] > sumArea[best])) {
                    best = c;
                }
            }
            if (best < 0 || count[best] < MIN_TAGS_IN_CLUSTER) return null;
            return sumTx[best] / count[best];
        }

        public void stop() {
            // Nothing to release.
        }
    }
}