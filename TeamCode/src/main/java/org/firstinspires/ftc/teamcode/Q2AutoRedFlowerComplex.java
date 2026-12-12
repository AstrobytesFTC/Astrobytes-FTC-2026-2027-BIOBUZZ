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
@Autonomous(name = " Q2 Auto Red Flower Complex", group = "Autonomous")
public class Q2AutoRedFlowerComplex extends LinearOpMode {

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
            // Use the same down positions as the working TeleOp.
            flowerServo.setPosition(0.4);
            flowerServo2.setPosition(0.4);

            telemetry.addLine("Pollinator DOWN command reached");
            telemetry.update();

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

    /*ublic class stopFlower implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            flowerServo.setPosition(0);
            flowerServo2.setPosition(0);
            return false;
        }
    }*/

    /*public class holdFlower implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            flowerServo.setPosition(0.80);
            flowerServo2.setPosition(0.80);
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
            feeder.setPower(-0.55);
            return false;
        }
    }

    // add this new one it reduces the speed for the reverse
    public class reverseShooterAndFeeder implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            feeder.setPower(0);
            pollenTurret.setVelocity(-300);
            return false;
        }
    }

    public class reverseShooter implements Action {
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            pollenTurret.setVelocity(-200);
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

        Pose2d beginPose = new Pose2d(new Vector2d(63, -16), Math.toRadians(0));
        MecanumDrive drive = new MecanumDrive(hardwareMap, beginPose);

        waitForStart();

        Action Scrimmage2Auto = drive.actionBuilder(beginPose)
                .lineToX(58)
                .stopAndAdd(new SequentialAction(
                        new frontShot(),
                        //new SleepAction(2.5),
                        // First feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed(),

                        //new SleepAction(1.5), // Pause for flywheel RPM recovery
                        //Second feed

                        new reverseFeed(),
                        new SleepAction (0.5),
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed()

                        //new SleepAction(1.5),

                        // Third feed
                       /* new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(1),
                        new stopFeed()
                        //new SleepAction(1.5)
//                        // Fourth feed
//                        new feedIn(),
//                        new SleepAction(0.4),
//                        new stopFeed(),
//                        // Stop shooter
//                        new stopShot()*/
                ))
                .stopAndAdd(new stopShot())
                .stopAndAdd(new SequentialAction(
                        new frontShot(),
                        //new SleepAction(2.5),
                        // First feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed()

                ))
                .stopAndAdd(new stopShot())


                // goes to flower
                .turnTo(Math.toRadians(-90))
                .strafeTo(new Vector2d(27,-45))
                .stopAndAdd(new flowerDown())
                .waitSeconds(0.50)
                .stopAndAdd(new startIntake())
                .stopAndAdd(new feedIn())
                .stopAndAdd(new reverseShooter())

                //goes to the flower and intakes
                .strafeTo(new Vector2d(27,-55.5))
                .waitSeconds(1.5)
                .strafeTo(new Vector2d(27,-45))
                .stopAndAdd(new stopFeed())




                .stopAndAdd(new flowerUp())
                .waitSeconds(0.25)
                .stopAndAdd(new stopIntake())


                // goes to shoot again after intaking flower
                .strafeTo(new Vector2d(-26,-33))

                // second shot
                .turnTo(Math.toRadians(180))
                .strafeTo(new Vector2d(-40,-10))
                .stopAndAdd(new SequentialAction(
                        new reverseFeed(),
                        new SleepAction(0.35),
                        new stopFeed(),
                        new frontShot(),
                        //new SleepAction(2.5),
                        // First feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed(),

                        //new SleepAction(1.5), // Pause for flywheel RPM recovery
                        //Second feed

                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.4),
                        new stopFeed()

                        //new SleepAction(1.5),

                        // Third feed
                       /* new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(1),
                        new stopFeed()
                        //new SleepAction(1.5)
//                        // Fourth feed
//                        new feedIn(),
//                        new SleepAction(0.4),
//                        new stopFeed(),
//                        // Stop shooter
//                        new stopShot()*/
                ))
                .stopAndAdd(new stopShot())
                .waitSeconds(0.5)
                //second shot
                //second shot
                .stopAndAdd(new SequentialAction(
                        new stopShot(),
                        new reverseFeed(),
                        new SleepAction(0.35),
                        new stopFeed(),
                        new frontShot(),
                        //new SleepAction(2.5),
                        // First feed
                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.5),
                        new stopFeed(),

                        //new SleepAction(1.5), // Pause for flywheel RPM recovery
                        //Second feed

                        new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(0.5),
                        new stopFeed()

                        //new SleepAction(1.5),

                        // Third feed
                      /*  new waitForShooterSpeed(),
                        new feedIn(),
                        new SleepAction(1),
                        new stopFeed()
                        //new SleepAction(1.5)
//                        // Fourth feed
//                        new feedIn(),
//                        new SleepAction(0.4),
//                        new stopFeed(),
//                        // Stop shooter
//                        new stopShot()*/
                ))
                .stopAndAdd(new stopShot())




                // stop all subsystems


                //goes to parking zone
                .strafeTo(new Vector2d(-36, -57))
                .turnTo(Math.toRadians(90))

                /*
                .strafeTo(new Vector2d(-15, -56))
                .turnTo(Math.toRadians(90
                 */




                .build();


        Actions.runBlocking(Scrimmage2Auto);

// Keep the flower raised after parking until autonomous is stopped
        while (opModeIsActive()) {
            flowerServo.setPosition(0.80);
            flowerServo2.setPosition(0.80);
            sleep(20);
        }

    }
}
