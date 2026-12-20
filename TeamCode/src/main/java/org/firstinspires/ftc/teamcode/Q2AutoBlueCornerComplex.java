package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.SleepAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@Autonomous(name = "Q2 Auto Blue Corner Complex", group = "Autonomous")
public class Q2AutoBlueCornerComplex extends LinearOpMode {

    private DcMotor intake;
    private DcMotorEx feeder;
    private DcMotorEx pollenTurret;
    private DcMotorEx nectarTurret;

    private Servo pollenServo;
    private Servo nectarServo;
    private Servo flowerServo;
    private Servo flowerServo2;

    public static double velocityPowerFar = 1300;
    public static double velocityPowerNear = 1725;

    public class frontShot implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            pollenTurret.setVelocity(velocityPowerNear);
            return false;
        }
    }

    public class stopShot implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            pollenTurret.setVelocity(0);
            return false;
        }
    }

    public class feedIn implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            feeder.setPower(1);
            return false;
        }
    }

    public class stopFeed implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            feeder.setPower(0);
            return false;
        }
    }

    public class startIntake implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            intake.setPower(-1);
            return false;
        }
    }

    public class stopIntake implements Action{
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            intake.setPower(0);
            return false;
        }
    }

    public class flowerDown implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            flowerServo.setPosition(0.4);
            flowerServo2.setPosition(0.4);
            return false;
        }
    }

    public class flowerUp implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            flowerServo.setPosition(0.80);
            flowerServo2.setPosition(0.80);
            return false;
        }
    }

    /*public class stopFlower implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            flowerServo.setPosition(0);
            flowerServo2.setPosition(0);
            return false;
        }
    }

    public class holdFlower implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            flowerServo.setPosition(0.15);
            flowerServo2.setPosition(0.15);
            return false;
        }
    }*/
    public class waitForShooterSpeed implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            boolean pollenReady =
                    Math.abs(pollenTurret.getVelocity() - velocityPowerNear)
                            <= velocityPowerNear * 0.05;

            telemetry.addData("Pollen speed", "%.0f ticks/s",
                    pollenTurret.getVelocity());


            telemetry.addData("Pollen ready", pollenReady);

            telemetry.update();

            return !pollenReady;
        }
    }
    public class reverseFeed implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            feeder.setPower(-0.4);
            return false;
        }
    }

    public class reverseShooterAndFeeder implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            pollenTurret.setVelocity(-300); // Reverse, ticks/second
            feeder.setPower(-0.55);
            return false;
        }
    }





    @Override
    public void runOpMode() {
        intake = hardwareMap.dcMotor.get("intake");
        feeder = hardwareMap.get(DcMotorEx.class, "feeder");
        pollenTurret = hardwareMap.get(DcMotorEx.class, "pt");
        nectarTurret = hardwareMap.get(DcMotorEx.class, "nt");
        pollenTurret.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(15, 15.2, 0.0, 0.0));
        nectarTurret.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(14.3, 15.0, 0.0, 0.0));


        pollenServo = hardwareMap.get(Servo.class, "ps");
        nectarServo = hardwareMap.get(Servo.class, "ns");
        flowerServo = hardwareMap.get(Servo.class, "fs");
        flowerServo2 = hardwareMap.get(Servo.class, "fs2");

        // ---------------- Turret setup ----------------
        pollenTurret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenTurret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenTurret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pollenTurret.setDirection(DcMotorSimple.Direction.REVERSE);

        Pose2d beginPose = new Pose2d(new Vector2d(-63, 16), Math.toRadians(180));
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);

        waitForStart();

        Action Scrimmage2Auto = drive.actionBuilder(beginPose)

                .lineToX(-58)
                .stopAndAdd(new SequentialAction(
                        new frontShot(),
                        // new SleepAction(2.5),
                        // First feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed(),

                        // new SleepAction(1.5), // Pause for flywheel RPM recovery
                        //Second feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed()
                ))
                .stopAndAdd(new stopShot())


                //turn and go to the intake position & put the flower servo down
                .turnTo(Math.toRadians(90))

                .strafeTo(new Vector2d(-66,40))
                .stopAndAdd(new flowerDown())
                .stopAndAdd(new startIntake())
                .stopAndAdd(new feedIn())


                .waitSeconds(0.25)
                // .stopAndAdd(new stopFlower())


                //intake starts

                .strafeTo(new Vector2d(-66,54))
                .strafeTo(new Vector2d(-66,40))
                .waitSeconds(0.5)
                .stopAndAdd(new flowerUp())
                .stopAndAdd(new stopIntake())
                .stopAndAdd(new stopFeed())


                .strafeTo(new Vector2d(-58,16))
                .turnTo(Math.toRadians(180))
                .stopAndAdd(new SequentialAction(
                        new frontShot(),
                        // new SleepAction(2.5),
                        // First feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed(),

                        // new SleepAction(1.5), // Pause for flywheel RPM recovery
                        //Second feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed()
                ))
                .stopAndAdd(new stopShot())

                .strafeTo(new Vector2d(0,54))
                .turnTo(Math.toRadians(0))
                .strafeTo(new Vector2d(45,25))
                .stopAndAdd(new flowerDown())
                .stopAndAdd(new startIntake())
                .stopAndAdd(new feedIn())
                .strafeTo(new Vector2d(55,25))
                .waitSeconds(1)
                .strafeTo(new Vector2d(45,25))
                .stopAndAdd(new flowerUp())
                .stopAndAdd(new stopIntake())
                .stopAndAdd(new stopFeed())


                .strafeTo(new Vector2d(52,15))
                .stopAndAdd(new SequentialAction(
                        new frontShot(),
                        // new SleepAction(2.5),
                        // First feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed(),

                        // new SleepAction(1.5), // Pause for flywheel RPM recovery
                        //Second feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed()
                ))
                .stopAndAdd(new stopShot())

                // goes to the parking zone and turns
                .strafeTo(new Vector2d(15, 58))
                .turnTo(Math.toRadians(360))
                .build();

        Actions.runBlocking(Scrimmage2Auto);


        while (opModeIsActive()) {
            flowerServo.setPosition(0.80);
            flowerServo2.setPosition(0.80);
            sleep(20);
        }

        flowerServo.setPosition(0);
        flowerServo2.setPosition(0);
    }
}
