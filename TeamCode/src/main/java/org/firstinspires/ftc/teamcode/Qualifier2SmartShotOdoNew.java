package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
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
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Config
@TeleOp(name = "Qual 2 SmartShot ODO AIM (test with ll)", group = "Qualifier")
public class Qualifier2SmartShotOdoNew extends LinearOpMode {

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
    private static final double POLLEN_FORWARD = 0.5;   // where the turret goes at START (straight)
    private static final double NECTAR_FORWARD = 0.0;

    // Manual turret control. Flip a sign to -1.0 if that turret moves the wrong way.
    private static final double MANUAL_TURRET_SPEED = 0.05;
    private static final double JOYSTICK_DEADZONE = 0.10;
    private static final double POLLEN_STICK_SIGN = 1.0;
    private static final double NECTAR_STICK_SIGN = 1.0;

    // ---------------- Odometry aiming constants ----------------
    // These are "public static" (not final) so you can change them live from
    // FTC Dashboard (192.168.43.1:8080/dash) under Configuration -> Qualifier2SmartShotOdo.
    // Changes made in Dashboard are lost when the app restarts: copy good values back here.
    // Each alliance has TWO hives (matches the 4 tag clusters: red 30-33 / 34-37,
    // blue 38-41 / 42-45). The turret aims at whichever of your two is closer.
    // Positions are in the SAME coordinate system as your autos (inches).
    // From Meep Meep (A = left / -X side, B = right / +X side). Fine-tune if needed.
    public static double BLUE_HIVE_A_X = -7.0;
    public static double BLUE_HIVE_A_Y = 17.4;
    public static double BLUE_HIVE_B_X = 27.5;
    public static double BLUE_HIVE_B_Y = 18.7;
    public static double RED_HIVE_A_X  = 3.7;
    public static double RED_HIVE_A_Y  = -0.8;
    public static double RED_HIVE_B_X  = 31.3;
    public static double RED_HIVE_B_Y  = -3.9;

    // How much closer the other hive must be before the turret switches to it.
    // Stops the turret flicking back and forth when you're halfway between them.
    public static double HIVE_SWITCH_MARGIN = 6.0; // inches

    // Which way the turret points when the servo is at SERVO_CENTER, relative to the
    // robot's front. 180 = straight out the BACK of the robot (turrets mounted on the back).
    // 0 = straight out the front. Use 90 / -90 if the turret's middle points left / right.
    public static double TURRET_MOUNT_ANGLE_DEG = 180.0;

    // Turret servo calibration. TODO: measure these.
    //   SERVO_CENTER : servo position when the turret points in its "middle" direction
    //                  (straight out the back, if TURRET_MOUNT_ANGLE_DEG = 180)
    //   SERVO_PER_RAD: servo units per radian of turret rotation
    //                  (command 0.3 and 0.7, measure the angle between them,
    //                   SERVO_PER_RAD = 0.4 / thatAngleInRadians)
    //   SERVO_SIGN   : flip to -1.0 if the turret swings away from the hive
    public static double SERVO_CENTER  = 0.5;   // straight (0.5)
    public static double SERVO_PER_RAD = 0.55;  // estimate: 0.2 of servo = 15 deg. RE-MEASURE once the turret stops slipping
    public static double SERVO_SIGN    = 1.0;

    // Limits of the pollen turret servo. The code never sends the servo past these.
    // Nothing physically blocks the turret now, so the full servo range is allowed.
    // If something is ever added that the turret can hit, set these just inside it.
    public static double SERVO_MIN = 0.0;
    public static double SERVO_MAX = 1.0;

    // Pose to snap to when the driver presses Gamepad 1 Y (robot squared up at a known spot).
    // TODO: pick a spot your drivers can reliably drive to, e.g. against a wall.
    // Blue: robot at the Blue Easy start, intake against the flower wall.
    // Red uses the mirror image (same X, negative Y, same heading).
    // Set X/Y to where the robot's CENTER really is (measure it), so camera correction agrees.
    public static double RESET_X = 67.0;
    public static double RESET_Y = 40.0;
    public static double RESET_HEADING_DEG = 0.0;

    // Where the turret's pivot sits on the robot, relative to the robot's center (inches).
    // Aiming from the turret instead of the robot center matters most up close.
    // TODO: measure. X = forward(+)/back(-), Y = left(+)/right(-). 0, 0 = turret at center.
    // Turrets on the back of the robot => TURRET_OFFSET_X is NEGATIVE (e.g. -6.0).
    public static double TURRET_OFFSET_X = -5.5;  // measured
    public static double TURRET_OFFSET_Y = 3.0;   // measured (toward robot's left)

    // ---------------- Limelight turret aiming (Limelight mode) ----------------
    // The Limelight is on the nectar turret which does not move, so the camera is fixed
    // to the robot. The camera's tx (degrees the hive is off-center) tells us directly
    // which angle the POLLEN turret needs, so pollen jumps straight there (like odometry mode).
    //   LL_CAMERA_ANGLE_DEG: where the camera points, measured from pollen's "straight back".
    //                        0 = camera also points straight back. + = toward robot's right.
    //   LL_TX_SIGN        : flip to -1 if pollen swings the WRONG way when the hive is off-center.
    //   LL_OFFSET_DEG     : add a few degrees if pollen always ends up a little to one side
    //                       (the camera and the pollen barrel are in different spots).
    public static double LL_CAMERA_ANGLE_DEG = 0.0;
    public static double LL_TX_SIGN = 1.0;
    public static double LL_OFFSET_DEG = 0.0;

    // ---------------- Limelight inside odometry mode ----------------
    // Odometry aims as usual. When the camera sees the target hive's tags, it measures
    // how far off odometry is (Limelight angle - odometry angle) and slowly learns that
    // as a TRIM that is added to every odometry aim. The trim stays when tags disappear,
    // so drift is cancelled out. It resets when you press Gamepad 1 Y.
    //   USE_LL_IN_ODO        : turn the whole thing on/off
    //   LL_TRIM_GAIN         : how fast the trim follows the camera (0..1). Lower = steadier.
    //   LL_ODO_MAX_DIFF_DEG  : ignore the camera if it disagrees with odometry by more than this
    //                          (it's probably looking at the other hive, or a bad frame)
    //   LL_MAX_TRIM_DEG      : the trim can never get bigger than this
    public static boolean USE_LL_IN_ODO = true;
    public static double LL_TRIM_GAIN = 0.3;
    public static double LL_ODO_MAX_DIFF_DEG = 15.0;
    public static double LL_MAX_TRIM_DEG = 20.0;

    // ---------------- "Aimed" light (goBILDA RGB Indicator Light, config name "light") ----------------
    // The light shows a color for each servo position. These defaults are the usual goBILDA
    // values; if a color looks wrong, change the number in Dashboard until it's right.
    public static double LIGHT_AIMED = 0.500;       // green
    public static double LIGHT_NOT_AIMED = 0.277;   // red
    public static double LIGHT_OFF = 0.0;           // off (only used when LIGHT_SHOWS_TAGS = false)
    // true  = green whenever the Limelight sees a usable cluster of your alliance's hive tags
    //         (at least 2 tags of one hive), red when it doesn't. Works in every mode.
    // false = green when the turret is aimed in odometry mode (old behavior).
    public static boolean LIGHT_SHOWS_TAGS = true;
    // Stay green this long after the tags were last seen, so a dropped frame doesn't flicker.
    public static double LIGHT_TAG_HOLD_SEC = 0.2;
    // "Aimed" = hive is inside the turret's range AND the turret target has held still this long
    // (gives the servo time to actually get there).
    public static double AIMED_SETTLE_SEC = 0.25;
    // Target changes smaller than this (servo units) count as "holding still".
    public static double AIMED_SETTLE_TOLERANCE = 0.01;

    // ---------------- Limelight drift correction (Kalman filter) ----------------
    // Off until odometry aiming works. Turn on once the Limelight outputs a robot
    // pose in the same field coordinates as your autos.
    public static boolean CAMERA_CORRECTION = false;

    // The Limelight rides on the NECTAR turret, so that turret must not move.
    // When true, the nectar servo is held at NECTAR_CAMERA_POSITION every loop.
    // Find the value where the nectar turret (camera) points straight back, live in Dashboard.
    public static boolean HOLD_NECTAR = false;
    public static double NECTAR_CAMERA_POSITION = 0.0;
    // (HOLD_NECTAR is only used when NECTAR_MANUAL = false.)

    // ---------------- Nectar turret: auto in odometry mode, manual otherwise ----------------
    // Nectar goes to NECTAR_START_POSITION at START and then only moves with
    // Gamepad 2's RIGHT stick. In odometry mode it aims at the hive by itself.
    // The Limelight rides on nectar, so the code uses nectar's angle to know where
    // the camera is looking (for pollen's Limelight aim and the trim).
    public static boolean NECTAR_MANUAL = true;      // false = old behavior (nectar not moved, see HOLD_NECTAR)
    public static double NECTAR_START_POSITION = 0.5;
    // Used only to work out where the camera points. TODO: check on the nectar turret.
    public static double NECTAR_SERVO_CENTER  = 0.5;   // nectar servo value when it points straight back
    public static double NECTAR_SERVO_PER_RAD = 0.45;  // tuned
    public static double NECTAR_SERVO_SIGN    = 1.0;
    public static double NECTAR_SERVO_MIN = 0.0;       // stick can't push nectar past these
    public static double NECTAR_SERVO_MAX = 1.0;
    // Camera readings are only used once nectar has held still this long (the image lags while it moves).
    public static double CAMERA_SETTLE_SEC = 0.3;

    // ---------------- Nectar + camera position (MEASURE THESE) ----------------
    // Defaults = old behavior (nectar aims from pollen's spot, camera on the barrel line).
    // Where the nectar turret's pivot is on the robot (inches), same way as TURRET_OFFSET_X/Y:
    //   X = forward(+)/back(-), Y = robot's left(+)/right(-), from the robot's center.
    public static double NECTAR_TURRET_OFFSET_X = -5.5;
    public static double NECTAR_TURRET_OFFSET_Y = -3.0;   // measured (toward robot's right)
    // How far the Limelight sits to the SIDE of nectar's barrel (inches), measured straight
    // across, with nectar pointing straight back. + = camera is toward the robot's LEFT of the
    // barrel, - = toward the robot's RIGHT.
    public static double CAMERA_SIDE_OFFSET = -3.5;        // measured
    // Extra nudge for nectar only (degrees, + = toward robot's right) if it's still a bit off.
    public static double NECTAR_AIM_OFFSET_DEG = -2.0;   // tuned

    // How much odometry uncertainty grows each loop (inches). ~0.1 mm, from team FRITES.
    public static double MODEL_VARIANCE = 0.004;
    // How noisy one camera reading is (inches). ~50 mm, from team FRITES.
    // Bigger = trust the camera less.
    public static double CAMERA_VARIANCE = 2.0;

    // Only use the camera after this many readings in a row agree with each other.
    public static int STABLE_FRAMES_NEEDED = 3;
    // Two readings "agree" if they're within this distance (inches). ~15 cm.
    public static double STABLE_DISTANCE = 6.0;
    // Ignore a tag if the pose it gives is tilted more than this (degrees).
    // The robot is flat on the floor, so a tilted result means a bad detection.
    public static double MAX_TAG_PITCH_DEG = 5.0;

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
    private Servo nectarServo;   // nectar turret, carries the Limelight
    private Servo light;         // goBILDA RGB Indicator Light ("light")

    private IMU imu;
    private Limelight3A limelight;
    private PinpointLocalizer localizer;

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
    //   Gamepad 2 D-pad LEFT          = AUTO (odometry)
    //   Gamepad 2 D-pad RIGHT         = MANUAL (joysticks)
    //   Gamepad 2 LEFT STICK pressed  = AUTO (old Limelight tracking, backup)
    private enum TurretMode { MANUAL, ODOMETRY, LIMELIGHT }
    private TurretMode turretMode = TurretMode.MANUAL;
    private boolean lastResetPose = false;
    private boolean targetingHiveA = true;   // which of your two hives is the current target
    private double lastTurretAngleDeg = 0;   // for telemetry: angle the code wants the turret at

    // Limelight-in-odometry trim (degrees) and its frame tracking.
    private double llTrimDeg = 0;
    private double llOdoLastTimestamp = -1;
    private boolean llOdoUsedThisFrame = false;

    // "Aimed" light state.
    private final ElapsedTime aimSettleTimer = new ElapsedTime();
    private double lastAimTarget = -1;
    private final ElapsedTime tagSeenTimer = new ElapsedTime();

    // Nectar (manual) state.
    private double nectarPos = 0.0;                     // last commanded nectar servo position
    private final ElapsedTime nectarMovedTimer = new ElapsedTime();   // time since nectar last moved
    private boolean tagsEverSeen = false;
    private double nectarSettleRef = 0.0;              // used to tell when nectar really moved

    // Kalman filter state: how unsure we are about X and Y right now (inches).
    private double varianceX = MODEL_VARIANCE;
    private double varianceY = MODEL_VARIANCE;
    // Camera stability tracking.
    private int stableFrames = 0;
    private boolean hasLastCamPose = false;
    private double lastCamX = 0, lastCamY = 0;
    private double lastLimelightTimestamp = -1;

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
        return Range.clip(currentPosition + joystick * MANUAL_TURRET_SPEED, SERVO_MIN, SERVO_MAX);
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
        nectarServo = hardwareMap.get(Servo.class, "ns");
        light = hardwareMap.get(Servo.class, "light");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        // Pinpoint, starting from wherever auto left the robot.
        // PinpointLocalizer saves the pose to PoseStorage every update.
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

        // Position flower servos after match START (no movement during INIT)
        flowerServo.setPosition(FLOWER1_UP);
        flowerServo2.setPosition(FLOWER2_UP);

        double headingOffset =
                imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // Nectar aligner locks to 0.5 position and stays fixed
//        nectarAligner.moveTo(0.5);

        limelight.start();

        // Nectar starts at NECTAR_START_POSITION (sent in the first loop).
        nectarPos = NECTAR_START_POSITION;
        nectarMovedTimer.reset();

        while (opModeIsActive()) {

            // ---------------- Nectar turret: Gamepad 2 right stick X (except odometry mode) ----------------
            if (NECTAR_MANUAL) {
                double nectarStick = gamepad2.right_stick_x;
                if (turretMode != TurretMode.ODOMETRY && Math.abs(nectarStick) >= JOYSTICK_DEADZONE) {
                    double newPos = Range.clip(
                            nectarPos + NECTAR_STICK_SIGN * nectarStick * MANUAL_TURRET_SPEED,
                            NECTAR_SERVO_MIN, NECTAR_SERVO_MAX);
                    if (newPos != nectarPos) {
                        nectarPos = newPos;
                        nectarMovedTimer.reset();   // camera is moving, don't trust it yet
                    }
                }
                nectarServo.setPosition(nectarPos);
            } else if (HOLD_NECTAR) {
                nectarServo.setPosition(NECTAR_CAMERA_POSITION);
            }

            // ---------------- Localization ----------------
            localizer.update();

            // Gamepad 1 Y: robot is at the known reset spot, snap the pose to it.
            boolean resetPressed = gamepad1.y;
            if (resetPressed && !lastResetPose) {
                double resetY = blueAlliance ? RESET_Y : -RESET_Y;
                localizer.setPose(new Pose2d(new Vector2d(RESET_X, resetY), Math.toRadians(RESET_HEADING_DEG)));
                llTrimDeg = 0;   // fresh pose -> start the Limelight trim over
            }
            lastResetPose = resetPressed;

            Pose2d pose = localizer.getPose();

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
                turretMode = TurretMode.ODOMETRY;
            } else if (gamepad2.dpad_right) {
                turretMode = TurretMode.MANUAL;
            } else if (gamepad2.left_stick_button) {
                turretMode = TurretMode.LIMELIGHT;
            }




            // Switch which alliance's tags are tracked.
            checkAllianceButtons();

            telemetry.addData("TURRET MODE", turretMode);
            telemetry.addData("SERVO_CENTER (straight back)", "%.3f", SERVO_CENTER);
            telemetry.addData("INTAKE SPEED", intakeHighSpeed ? "85% (BOOST)" : "80% (BASE)");
            telemetry.addData("ALLIANCE", allianceName() + " (tags " + tagRangeText() + ")");

            LLResult result = limelight.getLatestResult();

            // Camera as a drift correction, not for aiming.
            if (CAMERA_CORRECTION) {
                pose = correctWithCamera(result, pose);
            }

            chooseHive(pose);

            boolean aimed = false;

            if (turretMode == TurretMode.ODOMETRY) {
                // ---------------- Odometry aim (+ Limelight trim) ----------------
                double odoAngleDeg = Math.toDegrees(odoTurretAngle(pose));

                // Limelight: when it sees the target hive, learn how far off odometry is.
                llOdoUsedThisFrame = false;
                if (USE_LL_IN_ODO && cameraSteady() && result != null
                        && result.getTimestamp() != llOdoLastTimestamp) {
                    Double tx = pollenAligner.bestClusterTx(result);
                    if (tx != null) {
                        llOdoLastTimestamp = result.getTimestamp();
                        double llAngleDeg = cameraDirDeg() - LL_TX_SIGN * tx + LL_OFFSET_DEG;
                        // Where odometry says the hive should be, seen from the CAMERA's spot
                        // (the camera is beside nectar's barrel, not at pollen's pivot).
                        double expectedCamDeg = Math.toDegrees(cameraOdoAngle(pose));
                        double diff = llAngleDeg - expectedCamDeg;
                        // Only trust it if it roughly agrees (same hive, not a bad frame).
                        if (Math.abs(diff - llTrimDeg) <= LL_ODO_MAX_DIFF_DEG) {
                            llTrimDeg += LL_TRIM_GAIN * (diff - llTrimDeg);
                            llTrimDeg = Range.clip(llTrimDeg, -LL_MAX_TRIM_DEG, LL_MAX_TRIM_DEG);
                            llOdoUsedThisFrame = true;
                        }
                        telemetry.addData("LL angle vs odo (deg)", "%.1f vs %.1f", llAngleDeg, expectedCamDeg);
                    }
                }

                double aimAngleDeg = odoAngleDeg + llTrimDeg;
                lastTurretAngleDeg = aimAngleDeg;
                double rawTarget = SERVO_CENTER + SERVO_SIGN * Math.toRadians(aimAngleDeg) * SERVO_PER_RAD;
                double target = Range.clip(rawTarget, SERVO_MIN, SERVO_MAX);
                pollenAligner.setManualPosition(target);

                // Nectar aims at the same hive, using its own servo calibration.
                if (NECTAR_MANUAL) {
                    // Nectar's own angle to the hive (from its own pivot), plus the same trim.
                    double nectarAimDeg = Math.toDegrees(nectarOdoAngle(pose)) + llTrimDeg + NECTAR_AIM_OFFSET_DEG;
                    double nectarTarget = Range.clip(
                            NECTAR_SERVO_CENTER + NECTAR_SERVO_SIGN * Math.toRadians(nectarAimDeg) * NECTAR_SERVO_PER_RAD,
                            NECTAR_SERVO_MIN, NECTAR_SERVO_MAX);
                    telemetry.addData("Nectar odo angle (deg)", "%.1f", nectarAimDeg);
                    nectarPos = nectarTarget;
                    nectarServo.setPosition(nectarPos);
                    // Only count real moves, so tiny changes don't block the camera forever.
                    if (Math.abs(nectarPos - nectarSettleRef) > AIMED_SETTLE_TOLERANCE) {
                        nectarMovedTimer.reset();
                        nectarSettleRef = nectarPos;
                    }
                }

                // Aimed = target is inside the servo range and has held still for a moment.
                boolean inRange = rawTarget >= SERVO_MIN && rawTarget <= SERVO_MAX;
                if (lastAimTarget < 0 || Math.abs(target - lastAimTarget) > AIMED_SETTLE_TOLERANCE) {
                    aimSettleTimer.reset();
                    lastAimTarget = target;
                }
                aimed = inRange && aimSettleTimer.seconds() >= AIMED_SETTLE_SEC;

                telemetry.addData("Odo turret target", "%.3f", target);
                telemetry.addData("LL trim (deg)", "%.1f%s", llTrimDeg, llOdoUsedThisFrame ? "  (camera)" : "");
                if (!inRange) telemetry.addLine("ODO: HIVE OUT OF TURRET RANGE - turn the robot");
                // Angle from straight back to the hive. + = toward robot's right, - = left.
                telemetry.addData("Odo turret angle (deg)", "%.1f", lastTurretAngleDeg);
                telemetry.addData("Odo hive (x, y)", "%.1f, %.1f", hiveX(), hiveY());
            } else if (turretMode == TurretMode.LIMELIGHT) {
                // ---------------- Limelight aim (camera on the fixed nectar turret) ----------------
                Double tx = pollenAligner.bestClusterTx(result);
                if (tx != null) {
                    // Camera's right = robot's left when the camera looks out the back,
                    // so a hive at +tx needs pollen at -tx (flip LL_TX_SIGN if backwards).
                    // cameraDirDeg() = where the camera points (follows nectar if you moved it).
                    double angleDeg = cameraDirDeg() - LL_TX_SIGN * tx + LL_OFFSET_DEG;
                    double target = Range.clip(
                            SERVO_CENTER + SERVO_SIGN * Math.toRadians(angleDeg) * SERVO_PER_RAD,
                            SERVO_MIN, SERVO_MAX);
                    pollenAligner.setManualPosition(target);
                    telemetry.addData("LL tx (deg)", "%.1f", tx);
                    telemetry.addData("LL pollen angle (deg)", "%.1f", angleDeg);
                    telemetry.addData("LL pollen target", "%.3f", target);
                } else {
                    // No good tags this frame: keep the turret where it is.
                    telemetry.addLine("LL: no tag cluster - holding turret");
                }
            } else {
                pollenAligner.resetTimer();
                // nectarAligner.resetTimer();

                // Nectar uses the RIGHT stick, so pollen uses only the LEFT stick.
                // (With NECTAR_MANUAL = false, either stick moves pollen, like before.)
                double joystick = NECTAR_MANUAL
                        ? gamepad2.left_stick_x
                        : ((Math.abs(gamepad2.right_stick_x) > JOYSTICK_DEADZONE)
                        ? gamepad2.right_stick_x
                        : gamepad2.left_stick_x);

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

            if (NECTAR_MANUAL) {
                telemetry.addData("Nectar servo", "%.3f  (camera %.1f deg from straight back)",
                        nectarPos, cameraDirDeg());
            }

            // ---------------- Light ----------------
            if (turretMode != TurretMode.ODOMETRY) {
                lastAimTarget = -1;   // restart the "aimed" settle check next time
            }

            // Does the Limelight see a usable cluster of our hive tags right now?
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

    // ---------------- Odometry aiming ----------------

    // Picks the closer of your alliance's two hives. Call once per loop, before aiming.
    private void chooseHive(Pose2d pose) {
        double ax = blueAlliance ? BLUE_HIVE_A_X : RED_HIVE_A_X;
        double ay = blueAlliance ? BLUE_HIVE_A_Y : RED_HIVE_A_Y;
        double bx = blueAlliance ? BLUE_HIVE_B_X : RED_HIVE_B_X;
        double by = blueAlliance ? BLUE_HIVE_B_Y : RED_HIVE_B_Y;

        double distA = Math.hypot(ax - pose.position.x, ay - pose.position.y);
        double distB = Math.hypot(bx - pose.position.x, by - pose.position.y);

        // Only switch when the other hive is clearly closer (hysteresis).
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

    // Robot pose -> servo position that points the turret at the hive.
    // Where the turret pivot is on the field. Rotates the turret's offset by the
    // robot's heading and adds it to the robot's position.
    private Vector2d turretFieldPosition(Pose2d pose) {
        double h = pose.heading.toDouble();
        double x = pose.position.x + TURRET_OFFSET_X * Math.cos(h) - TURRET_OFFSET_Y * Math.sin(h);
        double y = pose.position.y + TURRET_OFFSET_X * Math.sin(h) + TURRET_OFFSET_Y * Math.cos(h);
        return new Vector2d(x, y);
    }

    // Angle (radians) from the turret's straight-back direction to the hive.
    // + = toward the robot's right, - = left.
    private double odoTurretAngle(Pose2d pose) {
        Vector2d turret = turretFieldPosition(pose);
        double dx = hiveX() - turret.x;
        double dy = hiveY() - turret.y;
        double fieldAngle = Math.atan2(dy, dx);
        return AngleUnit.normalizeRadians(
                fieldAngle - pose.heading.toDouble() - Math.toRadians(TURRET_MOUNT_ANGLE_DEG));
    }

    // Angle (radians) from NECTAR's straight-back direction to the hive, from nectar's own pivot.
    // + = toward the robot's right.
    private double nectarOdoAngle(Pose2d pose) {
        return angleFromRobotPoint(pose, NECTAR_TURRET_OFFSET_X, NECTAR_TURRET_OFFSET_Y);
    }

    // Angle (radians, from straight back, + = robot's right) to the hive as seen from the
    // CAMERA's spot. The camera rides on nectar, CAMERA_SIDE_OFFSET inches beside the barrel,
    // so its spot moves around nectar's pivot as nectar turns.
    private double cameraOdoAngle(Pose2d pose) {
        // Nectar's barrel direction on the robot (0 = robot front, counter-clockwise).
        double nectarRad = Math.toRadians(nectarServoToAngleDeg(nectarPos));
        double theta = Math.toRadians(TURRET_MOUNT_ANGLE_DEG) + nectarRad;
        // "Robot's left of the barrel" when nectar points straight back = (sin theta, -cos theta).
        double camX = NECTAR_TURRET_OFFSET_X + CAMERA_SIDE_OFFSET * Math.sin(theta);
        double camY = NECTAR_TURRET_OFFSET_Y - CAMERA_SIDE_OFFSET * Math.cos(theta);
        return angleFromRobotPoint(pose, camX, camY);
    }

    // Angle (radians, from straight back, + = robot's right) from a point on the robot
    // (offX forward, offY left, inches from center) to the current hive.
    private double angleFromRobotPoint(Pose2d pose, double offX, double offY) {
        double h = pose.heading.toDouble();
        double px = pose.position.x + offX * Math.cos(h) - offY * Math.sin(h);
        double py = pose.position.y + offX * Math.sin(h) + offY * Math.cos(h);
        double fieldAngle = Math.atan2(hiveY() - py, hiveX() - px);
        return AngleUnit.normalizeRadians(fieldAngle - h - Math.toRadians(TURRET_MOUNT_ANGLE_DEG));
    }

    // Nectar servo position -> nectar angle (degrees from straight back).
    private double nectarServoToAngleDeg(double pos) {
        return Math.toDegrees((pos - NECTAR_SERVO_CENTER) / (NECTAR_SERVO_SIGN * NECTAR_SERVO_PER_RAD));
    }

    // Which way the camera (on the nectar turret) points, in degrees from straight back.
    private double cameraDirDeg() {
        double nectarDeg = 0.0;
        if (NECTAR_MANUAL) {
            nectarDeg = Math.toDegrees((nectarPos - NECTAR_SERVO_CENTER)
                    / (NECTAR_SERVO_SIGN * NECTAR_SERVO_PER_RAD));
        }
        return nectarDeg + LL_CAMERA_ANGLE_DEG;
    }

    // Has nectar (the camera) held still long enough to trust the camera?
    private boolean cameraSteady() {
        return !NECTAR_MANUAL || nectarMovedTimer.seconds() >= CAMERA_SETTLE_SEC;
    }

    private double odoTurretPosition(Pose2d pose) {
        Vector2d turret = turretFieldPosition(pose);
        double dx = hiveX() - turret.x;
        double dy = hiveY() - turret.y;

        // Direction from robot to hive, measured on the field.
        double fieldAngle = Math.atan2(dy, dx);

        // The turret rides on the robot, so subtract the robot's heading.
        // normalizeRadians keeps it in -PI..PI so it never goes the long way around.
        // Also subtract the direction the turret's "middle" points on the robot
        // (180 deg = out the back), so 0 means "aim straight down the turret's middle".
        double turretAngle = AngleUnit.normalizeRadians(
                fieldAngle - pose.heading.toDouble() - Math.toRadians(TURRET_MOUNT_ANGLE_DEG));
        lastTurretAngleDeg = Math.toDegrees(turretAngle);

        // Angle -> servo position.
        return Range.clip(SERVO_CENTER + SERVO_SIGN * turretAngle * SERVO_PER_RAD, SERVO_MIN, SERVO_MAX);
    }

    private double distanceToHive(Pose2d pose) {
        Vector2d turret = turretFieldPosition(pose);
        return Math.hypot(hiveX() - turret.x, hiveY() - turret.y);
    }

    // Limelight drift correction, based on team FRITES' KalmanFilter + LimelightHandler.
    // Call once per loop. Only X and Y are corrected; the Pinpoint's heading is kept.
    private Pose2d correctWithCamera(LLResult result, Pose2d pose) {
        // PREDICT: every loop on odometry alone makes us a little less sure.
        varianceX += MODEL_VARIANCE;
        varianceY += MODEL_VARIANCE;

        if (result == null || !result.isValid() || result.getFiducialResults() == null) {
            stableFrames = 0;
            hasLastCamPose = false;
            return pose;
        }

        // Same frame as last loop: nothing new to use.
        if (result.getTimestamp() == lastLimelightTimestamp) return pose;
        lastLimelightTimestamp = result.getTimestamp();

        // Average the robot position from every tag that looks trustworthy.
        double sumX = 0, sumY = 0;
        int count = 0;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            org.firstinspires.ftc.robotcore.external.navigation.Pose3D p = tag.getRobotPoseFieldSpace();
            if (p == null) continue;
            if (Math.abs(p.getOrientation().getPitch(AngleUnit.DEGREES)) > MAX_TAG_PITCH_DEG) continue;
            sumX += p.getPosition().x * 39.3701;   // meters -> inches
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

        // Throw away anything outside the field (144 in square, centered on 0).
        if (Math.abs(camX) > 72 || Math.abs(camY) > 72) {
            stableFrames = 0;
            hasLastCamPose = false;
            return pose;
        }

        // Count how many readings in a row agree with each other.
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

        // UPDATE: the gain is the weight, worked out from how unsure each side is.
        double gainX = varianceX / (varianceX + CAMERA_VARIANCE);
        double gainY = varianceY / (varianceY + CAMERA_VARIANCE);

        double newX = pose.position.x + gainX * (camX - pose.position.x);
        double newY = pose.position.y + gainY * (camY - pose.position.y);

        // We just got a correction, so we're more sure now.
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
        private static final double MAX_STEP = 0.08;

        private final double minPosition = 0.0;
        private final double maxPosition = 1.0;
        private double currentPosition = 0.0;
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

        // Average tx (degrees) of the best visible cluster of this alliance's tags,
        // or null if there isn't one with at least MIN_TAGS_IN_CLUSTER tags.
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
            // No additional resources are owned by this controller.
        }
    }
}