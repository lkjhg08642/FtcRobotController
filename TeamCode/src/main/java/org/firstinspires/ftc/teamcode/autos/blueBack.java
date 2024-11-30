package org.firstinspires.ftc.teamcode.autos;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Trajectory;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.sun.source.doctree.StartElementTree;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.ArrayList;
import java.util.HashMap;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

@Autonomous(name = "blue back")
public class blueBack extends LinearOpMode {

    ArrayList<int[]> coords = new ArrayList<int[]>();
    //coords.add([27.625, 42.25]);


    public void runOpMode() {

        // 32.75 (robot is 13.5  width and 13.75 length)
        MecanumDrive pigeonBot = new MecanumDrive(hardwareMap, new Pose2d(27.625, 65.25, Math.toRadians(90)));
        //Intake intake = new Intake(hardwareMap);
        //Outtake outtake = new Outtake(hardwareMap);

        Action depositSpecimen = pigeonBot.actionBuilder(pigeonBot.pose)
//                .turnTo(Math.toRadians(0))
//                .lineToX(10)
//                .setTangent(0)
//                .setReversed(true)
                .strafeTo(new Vector2d(12.625, 42.25))
                //Move arms + wrist
                .build();



//        Action test = pigeonBot.actionBuilder(new Pose2d(0, 0, Math.toRadians(90)))
//                .afterTime(0, outtake.closeClaw())
//                .afterTime(1, outtake.slidesSetTop())
//                .waitSeconds(3)
//                .afterTime(0, outtake.highBasketArm())
//                .waitSeconds(3)
//                .afterTime(0, outtake.openClaw())
//                .afterTime(0, outtake.initArm())
//                .waitSeconds(3)
//                .afterTime(0, outtake.slidesSetBottom())

//                .build();
//        while (!isStopRequested() && !opModeIsActive()) {
//            String position = detection.locationOfProp();
//            telemetry.addData("Position during Init", position);
//            telemetry.update();
//        }

//        String startPosition = detection.locationOfProp();
//        telemetry.addData("Starting Position", startPosition);
//        telemetry.update();


        waitForStart();
        Actions.runBlocking(depositSpecimen);
//      To lift slides
        //        Actions.runBlocking(new ParallelAction(
//                outtake.updateSlides(),
//                new SequentialAction(
//                        test
//                )
//        ));
    }

}