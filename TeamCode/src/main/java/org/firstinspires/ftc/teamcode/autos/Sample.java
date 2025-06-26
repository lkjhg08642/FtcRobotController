package org.firstinspires.ftc.teamcode.autos;

import android.content.SharedPreferences;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

@Config
@Autonomous(name="Sample", group="autos")
public class Sample extends LinearOpMode {
    public static double robotWidth = 7;
    public static double robotHeight = 7.625;
    public static double[] startingPos = {24 - robotWidth, 72 - 1.25 - robotHeight};
    public static double[] preloadPos = {10.775, 35.65625};
    public static double[] firstSamplePos = {48.5, 41};
    public static double[] secondSamplePos = {58.525, 48.21875};
    public static double[] thirdSamplePos = {51.15, 35};
    public static double[] depositPos = {50.5, 50.5};
    public static double[] parkPos = {15, 10.3};


    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)));
        Intake intake = new Intake(hardwareMap);
        Outtake outtake = new Outtake(hardwareMap);

        Action trajectory = drive.actionBuilder(new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)))
                //Preload
                .setReversed(true)
                .setTangent(Math.toRadians(270))
                .splineTo(new Vector2d(depositPos[0] + 0.5, depositPos[1] - 1), Math.toRadians(45))
                .afterTime(0, new ParallelAction(outtake.closeClaw(), intake.stopIntake()))
                .afterTime(0.4, outtake.slidesSetTop())
                .afterTime(1.2, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(1.4, outtake.extendOuttake())
                .afterTime(1.75, outtake.openClaw())
                .waitSeconds(2.35)
                .afterTime(0, new ParallelAction(outtake.slidesSetIdle(), outtake.initArm(), outtake.initWrist(), outtake.retractOuttake()))
                //First Specimen
                .afterTime(0.6, new ParallelAction(outtake.initWrist(),intake.lowerIntake(), intake.intakeSample(), intake.extendIntake()))
                .splineTo(new Vector2d(firstSamplePos[0], firstSamplePos[1] + 5), Math.toRadians(267))
                .waitSeconds(0.65)
                .afterTime(0.35, new ParallelAction(intake.raiseIntake(), intake.retractIntake()))
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0] - 0.5, depositPos[1] - 1), Math.toRadians(52))
                .afterTime(0.7, outtake.slidesSetBottom()) // 0.3 -> 0.35
                .waitSeconds(0.8)
                .afterTime(0.5, outtake.closeClaw())
                .afterTime(0.9, new ParallelAction(outtake.slidesSetTop(), intake.stopIntake()))
                .afterTime(1.7, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(2, outtake.extendOuttake())
                .afterTime(2.25, outtake.specimenClaw())
                .waitSeconds(2.9)
                .afterTime(0, new ParallelAction(outtake.slidesSetIdle(), outtake.initArm(), outtake.initWrist(), outtake.retractOuttake()))
                //Second Specimen
                .strafeToLinearHeading(new Vector2d(secondSamplePos[0], secondSamplePos[1]), Math.toRadians(270))
                .afterTime(0, new ParallelAction(intake.extendIntake(), intake.lowerIntake(), intake.intakeSample()))
                .waitSeconds(1)
                .afterTime(0,  new ParallelAction(intake.retractIntake(), intake.raiseIntake()))
                .waitSeconds(0.65)
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0], depositPos[1]), Math.toRadians(45))
                .afterTime(0.8, outtake.slidesSetBottom())
                .waitSeconds(0.9)
                .afterTime(0, outtake.closeClaw())
                .afterTime(0.4, new ParallelAction(outtake.slidesSetTop(), intake.stopIntake()))
                .afterTime(1, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(1.3, outtake.extendOuttake())
                .afterTime(1.75, outtake.specimenClaw())
                .waitSeconds(2.35)
                .afterTime(0, new ParallelAction(outtake.slidesSetIdle(), outtake.initFirstArm(), outtake.initWrist(), outtake.retractOuttake()))
                //Third Sample
                .afterTime(0, intake.lowerIntake())
                .strafeToLinearHeading(new Vector2d(thirdSamplePos[0], thirdSamplePos[1]), Math.toRadians(325))
                .afterTime(0, new ParallelAction(intake.extendIntakeHalf(), intake.intakeSample()))
                .afterTime(0.3, outtake.initArm())
                .waitSeconds(1.4)
                .afterTime(0,  new ParallelAction(intake.retractIntake(), intake.raiseIntake()))
                .waitSeconds(1)
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0] - 2, depositPos[1] - 4.4), Math.toRadians(45))
                .afterTime(0.7, outtake.slidesSetBottom())
                .waitSeconds(0.8)
                .afterTime(0, outtake.closeClaw())
                .afterTime(0.4, new ParallelAction(outtake.slidesSetTop(), intake.stopIntake()))
                .afterTime(1.15, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(1.3, outtake.extendOuttake())
                .afterTime(1.75, outtake.specimenClaw())
                .waitSeconds(2)
                .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist(), outtake.retractOuttake()))
                .splineToLinearHeading(new Pose2d(parkPos[0] + 15, parkPos[1], Math.toRadians(0)), Math.toRadians(180))
//                .afterTime(0, outtake.raiseHooks())
                .lineToX(parkPos[0])
//                .waitSeconds(4)
                .afterTime(0, new ParallelAction(outtake.stopSlides(), intake.stopSlides()))
                .build();

        waitForStart();

        if (opModeIsActive()) {
            Actions.runBlocking(new ParallelAction(
                    trajectory, outtake.updateSlides(), intake.updateSlides()
            ));
            saveRobotPos(drive.localizer.getPose().position.x, drive.localizer.getPose().position.y, drive.localizer.getPose().heading.toDouble());
            sleep(1000);
        }
    }

    public void saveRobotPos(double x, double y, double heading) {
        SharedPreferences prefs = hardwareMap.appContext.getSharedPreferences("Robot_Pos", 0);
        SharedPreferences.Editor editor = prefs.edit();
        editor.putFloat("heading", (float) heading);
        editor.putFloat("x", (float) x);
        editor.putFloat("y", (float) y);
        editor.apply();
    }
}
