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
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import java.util.HashMap;

@Autonomous(name = "Blue Front Movement")
public class blueFrontMovement extends LinearOpMode {
    HashMap<int[], String> coords;
    PropDetection detection;
    String model = "blue_prop.tflite";
    @Override
    public void runOpMode() {

        coords = new HashMap<>();
        coords.put(new int[]{385, 140}, "middle"); // 385, 155
        coords.put(new int[]{50, 130}, "right"); // 80, 135
        detection = new PropDetection(model, coords, hardwareMap.get(WebcamName.class, "webcam"), true);

//        class liftSlides implements Action {
//            private boolean initalized = false;
//            private DcMotorEx leftSlide;
//            private DcMotorEx rightSlide;
//
//            public liftSlides (HardwareMap hardwareMap) {
//                leftSlide = hardwareMap.get(DcMotorEx.class, "leftSlide");
//                rightSlide = hardwareMap.get(DcMotorEx.class, "rightSLide");
//            }
//
//            @Override
//            public boolean run(@NonNull TelemetryPacket telemetryPacket) {
//                if (!initalized) {
//                    initalized = true;
//                }
//                return false;
//            }
//
//        }

        MecanumDrive pigeonBot = new MecanumDrive(hardwareMap, new Pose2d(-63.2, -40, Math.toRadians(0)));

        Action middle = pigeonBot.actionBuilder(pigeonBot.pose)
            .lineToX(-36)
            .lineToX(-40)
            .turn(Math.toRadians(90))
            .lineToY(20)
            .splineToConstantHeading(new Vector2d(-40,43), Math.toRadians(90))
            .splineToConstantHeading(new Vector2d(-38.8, 52.5), Math.toRadians(90))
            .lineToY(46)
            .strafeTo(new Vector2d(-13.5, 49.25))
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
                test
            ));
//        }
    }
}
