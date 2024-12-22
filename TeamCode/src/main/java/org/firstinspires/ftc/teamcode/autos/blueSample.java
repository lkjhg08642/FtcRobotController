package org.firstinspires.ftc.teamcode.autos;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

@Config
@Autonomous(name="blueSample", group="autos")
public class blueSample extends LinearOpMode {
    public static double robotWidth = 6.875;
    public static double robotHeight = 6.78125;
    public static double[] startingPos = {0 + robotWidth, 72 - robotHeight};
    public static double[] preloadPos = {3.25 + robotWidth, 29.875 + robotHeight};
    public static double[] firstSamplePos = {47.125, 40.21875};
    public static double[] secondSamplePos = {57 - robotWidth, 67.25 - robotHeight};
    public static double[] thirdSamplePos = {};
    public static double[] depositPos = {72 - 18, 72 - 10};



    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)));
        Intake intake = new Intake(hardwareMap);
        Outtake outtake = new Outtake(hardwareMap);

        Action trajectory = drive.actionBuilder(new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)))
                .strafeTo(new Vector2d(preloadPos[0], preloadPos[1]))
                .lineToY(preloadPos[1] + 5)
                .splineTo(new Vector2d(firstSamplePos[0], firstSamplePos[1]), Math.toRadians(270))
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0], depositPos[1]), Math.toRadians(45))
                //Add displacement to move arms
                .build();

        Action getFirstSpecimen = drive.actionBuilder(drive.pose)
                .splineTo(new Vector2d(firstSamplePos[0], firstSamplePos[1]), Math.toRadians(45))
//                .setTangent(Math.toRadians(90))
//                .splineTo(new Vector2d(depositPos[0], depositPos[1]), Math.toRadians(270))
                .build();

//        SequentialAction trajectories = new SequentialAction(depositPreload, getFirstSpecimen);
        waitForStart();

        if (opModeIsActive()) {
            Actions.runBlocking(new ParallelAction(
                    trajectory, outtake.updateSlides()
            ));
        }
    }
}
