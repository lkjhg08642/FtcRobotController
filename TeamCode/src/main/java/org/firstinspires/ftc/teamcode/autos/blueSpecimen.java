package org.firstinspires.ftc.teamcode.autos;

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
@Autonomous(name="blueSpecimen", group="autos")
public class blueSpecimen extends LinearOpMode {
    public static double robotWidth = 8.125;
    public static double robotHeight = 6.78125;
    public static double[] startingPos = {0 - robotWidth, 72 - robotHeight};
    public static double[] preloadPos = {-17 + robotWidth, 35.65625};
    public static double[] firstSamplePos1 = {-32, 35.65625};
    public static double[] firstSamplePos2 = {-40, 15};
    public static double[] secondSamplePos = {-54, 15};
    public static double[] thirdSamplePos = {49.125, 39.71875};
    public static double[] depositPos = {51, 59};
    

    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)));
        Intake intake = new Intake(hardwareMap);
        Outtake outtake = new Outtake(hardwareMap);

        Action trajectory = drive.actionBuilder(new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)))
                //Preload
                .afterTime(0, new ParallelAction(outtake.slidesSetSpecimen(), outtake.specimenArm()))
                .waitSeconds(0.35)
                .strafeTo(new Vector2d(preloadPos[0], preloadPos[1]))
                .afterTime(0, outtake.openClaw())
                .waitSeconds(0.1)
                .afterTime(0, intake.intakeSample())
                //First Sample
                .lineToY(preloadPos[1] + 5)
                .afterTime(0, new ParallelAction(outtake.initWrist(), outtake.initArm(), outtake.slidesSetBottom(),intake.lowerIntake()))
                .afterTime(0.7, new ParallelAction(intake.extendIntake(), intake.lowerIntake(), intake.intakeSample()))
                .splineTo(new Vector2d(firstSamplePos1[0], firstSamplePos1[1]), Math.toRadians(190))
                .strafeTo(new Vector2d(firstSamplePos2[0], firstSamplePos2[1]))
                .splineTo(new Vector2d(firstSamplePos2[0], firstSamplePos2[1]), Math.toRadians(90))
                .afterTime(0, new ParallelAction(intake.outtakeSample()))
                //Second Sample
                .strafeTo(new Vector2d(secondSamplePos[0], secondSamplePos[1]))

                /*.lineToY(firstSamplePos[1] - 10)
                .waitSeconds(0.5)
                .afterTime(0.75, intake.raiseIntake())
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0], depositPos[1]), Math.toRadians(45))
                .afterTime(0, new ParallelAction(outtake.closeClaw(), intake.stopIntake()))
                .afterTime(0.4, outtake.slidesSetTop())
                .afterTime(0.5, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(1.45, outtake.openClaw())
                .waitSeconds(2)
                .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist()))
                //Second Sample
                .strafeToLinearHeading(new Vector2d(secondSamplePos[0], secondSamplePos[1]), Math.toRadians(270))
                .afterTime(0, new ParallelAction(intake.extendIntake(), intake.lowerIntake(), intake.intakeSample()))
                .waitSeconds(1)
                .afterTime(0,  new ParallelAction(intake.retractIntake(), intake.raiseIntake()))
                .waitSeconds(0.65)
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0], depositPos[1]), Math.toRadians(45))
                .afterTime(0, new ParallelAction(outtake.closeClaw(), intake.stopIntake()))
                .afterTime(0.4, outtake.slidesSetTop())
                .afterTime(0.5, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(1.45, outtake.openClaw())
                .waitSeconds(2)
                .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist()))
                //Third Sample
                .strafeToLinearHeading(new Vector2d(thirdSamplePos[0], thirdSamplePos[1]), Math.toRadians(330))
                .afterTime(0, new ParallelAction(intake.extendIntake(), intake.lowerIntake(), intake.intakeSample()))
                .waitSeconds(1)
                .afterTime(0,  new ParallelAction(intake.retractIntake(), intake.raiseIntake()))
                .waitSeconds(1)
                .setReversed(true)
                .splineTo(new Vector2d(depositPos[0], depositPos[1]), Math.toRadians(45))
                .afterTime(0, new ParallelAction(outtake.closeClaw(), intake.stopIntake()))
                .afterTime(0.6, outtake.slidesSetTop())
                .afterTime(0.7, new ParallelAction(outtake.highBasketArm(), outtake.depositWrist()))
                .afterTime(1.65, outtake.openClaw())
                .waitSeconds(2.2)
                .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist()))
                 */
                .build();

        waitForStart();

        if (opModeIsActive()) {
            Actions.runBlocking(new ParallelAction(
                    trajectory, outtake.updateSlides()
            ));
        }
    }
}
