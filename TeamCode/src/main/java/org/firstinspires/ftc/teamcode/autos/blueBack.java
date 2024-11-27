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

import java.util.HashMap;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

@Autonomous(name = "Blue Front Movement")
public class blueBack extends LinearOpMode {


    public void runOpMode() {

        MecanumDrive pigeonBot = new MecanumDrive(hardwareMap, new Pose2d(-63.2, -40, Math.toRadians(0)));


        Action path = pigeonBot.actionBuilder(pigeonBot.pose)
//                .afterDisp(5, arm.close())
                .lineToX(-40)
//            .turn(Math.toRadians(90))
//            .lineToY(20)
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

        Outtake outtake = new Outtake(hardwareMap);

        Actions.runBlocking(new ParallelAction(
                outtake.updateSlides(),
                new SequentialAction(
                        outtake.closeClaw(),
                        outtake.slidesSetTop(),
                        outtake.openClaw(),
                        outtake.slidesSetBottom()

                )
        )
                );
//        }
    }
}