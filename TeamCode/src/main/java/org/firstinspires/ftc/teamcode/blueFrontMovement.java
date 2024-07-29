package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Trajectory;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.fasterxml.jackson.databind.annotation.JsonAppend;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.sun.source.doctree.StartElementTree;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import java.util.HashMap;

@Autonomous(name = "Blue Front Movement")
public class blueFrontMovement extends LinearOpMode {

    public class slides {
        private boolean initalized = false;
        private DcMotorEx leftSlide;
        private DcMotorEx rightSlide;
        private int downPos;
        private int upPos;

        public slides(HardwareMap hardwareMap, int dP, int uP) {
            downPos = dP;
            upPos = uP;

            leftSlide = hardwareMap.get(DcMotorEx.class, "leftSlide");
            rightSlide = hardwareMap.get(DcMotorEx.class, "rightSLide");

            leftSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            leftSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

            leftSlide.setDirection(DcMotor.Direction.REVERSE);
        }

        public class LiftUp implements Action {

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                leftSlide.setTargetPosition(1600);
                rightSlide.setTargetPosition(1600);
                leftSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                leftSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                leftSlide.setVelocity(700);
                leftSlide.setVelocity(700);

                packet.put("slidePos", leftSlide.getCurrentPosition());
                return true;
            }
        }

        public Action liftUp() {
            return new LiftUp();
        }

        public class LiftDown implements Action {
            // private boolean initialized = false;

            @Override
            public boolean run(@NonNull TelemetryPacket packet) {
                leftSlide.setTargetPosition(downPos);
                rightSlide.setTargetPosition(downPos);
                leftSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                leftSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                leftSlide.setVelocity(300);
                leftSlide.setVelocity(300);
                initalized = true;

                packet.put("slidePos", leftSlide.getCurrentPosition());
                return true;
            }
        }

        public Action liftDown() {
            return new LiftDown();
        }
    }
    class Arm {
        private boolean initalized = false;
        private Servo arm;
        private Servo claw;
        private double armUpPos;
        private double armDownPos;
        private double armMovingPos;
        private double clawOpen;
        private double clawClosed;

        public Arm(HardwareMap hardwareMap, double aUP, double aDP, double aMP, double cO, double cC) {
            armUpPos = aUP;
            armDownPos = aDP;
            clawOpen = cO;
            clawClosed = cC;
            armMovingPos = aMP;

            arm = hardwareMap.servo.get("arm");
            claw = hardwareMap.servo.get("intakeControl");

        }
        public class deposit implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                claw.setPosition(clawOpen);
                return false;
            }
        }
        public class close implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                claw.setPosition(clawClosed);
                return false;
            }
        }
        public class liftUpArm implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                arm.setPosition(armUpPos);
                return false;
            }
        }

        public class liftDownArm implements Action {
            @Override
            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
                arm.setPosition(armDownPos);
                return false;
            }

        }

        public Action liftDownArm() {
            return new liftDownArm();
        }

        public Action liftUpArm() {
            return new liftUpArm();
        }

        public Action deposit() {

            return new deposit();
        }

        public Action close() {
            return new close();
        }
    }


    HashMap<int[], String> coords;
    PropDetection detection;
    String model = "blue_prop.tflite";

    public void runOpMode() {

        coords = new HashMap<>();
        coords.put(new int[]{385, 140}, "middle"); // 385, 155
        coords.put(new int[]{50, 130}, "right"); // 80, 135
        detection = new PropDetection(model, coords, hardwareMap.get(WebcamName.class, "webcam"), true);

        MecanumDrive pigeonBot = new MecanumDrive(hardwareMap, new Pose2d(-63.2, -40, Math.toRadians(0)));

        Arm arm = new Arm(hardwareMap, 0.43, 0.037, 0, 0, 0.44);



        Action middle = pigeonBot.actionBuilder(pigeonBot.pose)
                .afterDisp(5, arm.close())
            .lineToX(-40)
//            .turn(Math.toRadians(90))
//            .lineToY(20)
            .afterDisp(5, arm.deposit())
            .lineToX(-40)
//            .splineToConstantHeading(new Vector2d(-40,43), Math.toRadians(90))
//            .splineToConstantHeading(new Vector2d(-38.8, 52.5), Math.toRadians(90))
//            .lineToY(46)
//            .strafeTo(new Vector2d(-13.5, 49.25))
            .build();


        Action test = pigeonBot.actionBuilder(new Pose2d(0, 0, Math.toRadians(90)))
                .lineToY(5)
                .build();
//        while (!isStopRequested() && !opModeIsActive()) {
//            String position = detection.locationOfProp();
//            telemetry.addData("Position during Init", position);
//            telemetry.update();
//        }

//        String startPosition = detection.locationOfProp();
//        telemetry.addData("Starting Position", startPosition);
//        telemetry.update();

        waitForStart();
//        if (opModeIsActive()) {
            Actions.runBlocking(new SequentialAction(
                middle
            ));
//        }
    }
}

