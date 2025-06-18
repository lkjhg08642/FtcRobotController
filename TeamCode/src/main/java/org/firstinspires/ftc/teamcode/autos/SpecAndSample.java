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

import org.firstinspires.ftc.teamcode.ConstantValues;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

@Config
@Autonomous(name="SpecAndSample", group="autos")
public class SpecAndSample extends LinearOpMode {
    public static double robotWidth = 7;
    public static double robotHeight = 7.625;
    public static double[] startingPos = {24 - robotWidth, 72 - robotHeight};
    public static double[] preloadPos = {9.5, 35.65625};
    public static double[] firstSamplePos = {47.725, 43.21875};
    public static double[] secondSamplePos = {58.725, 50.71875};
    public static double[] thirdSamplePos = {50, 38.81875};
    public static double[] depositPos = {51.45, 59.45};
    public static double[] parkPos = {15, 17.3};


    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)));
        ConstantValues.INTAKE_POWER = 1;
        Intake intake = new Intake(hardwareMap);
        Outtake outtake = new Outtake(hardwareMap);

        Action trajectory = drive.actionBuilder(new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)))
                //Preload
                .afterTime(0, new ParallelAction(outtake.slidesSetSpecimen(), outtake.specimenArm()))
                .waitSeconds(0.35)
                .strafeTo(new Vector2d(preloadPos[0], preloadPos[1] + 7))
                .lineToY(preloadPos[1])
                .afterTime(0, outtake.openClaw())
                .waitSeconds(0.1)
                //First Specimen
                .lineToY(preloadPos[1] + 5)
                .afterTime(0.5, new ParallelAction(outtake.initWrist(), outtake.initArm(), outtake.slidesSetBottom()))
                .splineTo(new Vector2d(firstSamplePos[0]-2, firstSamplePos[1] + 15), Math.toRadians(0))
                .strafeToLinearHeading(new Vector2d(firstSamplePos[0]+2, firstSamplePos[1] +6), Math.toRadians(270))
//                .turnTo(Math.toRadians(270))
//                .waitSeconds(0.25)
                .afterTime(0, new ParallelAction(intake.lowerIntake(), intake.intakeSample(), intake.extendIntake()))
                .waitSeconds(0.75)
                .afterTime(0.35, new ParallelAction(intake.raiseIntake(), intake.retractIntake()))
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0] + 1, depositPos[1] + 1), Math.toRadians(45))
                .afterTime(0, new ParallelAction(outtake.closeClaw(), intake.stopIntake()))
                .afterTime(0.4, outtake.slidesSetTop())
                .afterTime(0.5, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(0.8, outtake.extendOuttake())
                .afterTime(1.75, outtake.openClaw())
                .waitSeconds(2)
                .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist(), outtake.retractOuttake()))
                //Second Specimen
                .strafeToLinearHeading(new Vector2d(secondSamplePos[0], secondSamplePos[1]), Math.toRadians(270))
                .afterTime(0, new ParallelAction(intake.extendIntake(), intake.lowerIntake(), intake.intakeSample()))
                .waitSeconds(1)
                .afterTime(0,  new ParallelAction(intake.retractIntake(), intake.raiseIntake()))
                .waitSeconds(0.65)
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0] + 1, depositPos[1] + 1), Math.toRadians(45))
                .afterTime(0, new ParallelAction(outtake.closeClaw(), intake.stopIntake()))
                .afterTime(0.4, outtake.slidesSetTop())
                .afterTime(0.5, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(0.8, outtake.extendOuttake())
                .afterTime(1.75, outtake.openClaw())
                .waitSeconds(2)
                .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist(), outtake.retractOuttake()))
                //Third Sample
                .afterTime(0, intake.lowerIntake())
                .strafeToLinearHeading(new Vector2d(thirdSamplePos[0], thirdSamplePos[1]), Math.toRadians(330))
                .afterTime(0, new ParallelAction(intake.extendIntakeHalf(), intake.intakeSample()))
                .waitSeconds(1.4)
                .afterTime(0,  new ParallelAction(intake.retractIntake(), intake.raiseIntake()))
                .waitSeconds(0.75)
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0] - 1.85, depositPos[1] + 0.7), Math.toRadians(45))
                .afterTime(0, new ParallelAction(outtake.closeClaw(), intake.stopIntake()))
                .afterTime(0.5, outtake.slidesSetTop())
                .afterTime(0.6, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(0.8, outtake.extendOuttake())
                .afterTime(1.75, outtake.openClaw())
                .waitSeconds(2)
                .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist(), outtake.retractOuttake()))
                .splineToLinearHeading(new Pose2d(parkPos[0] + 10, parkPos[1], Math.toRadians(0)), Math.toRadians(180))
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
