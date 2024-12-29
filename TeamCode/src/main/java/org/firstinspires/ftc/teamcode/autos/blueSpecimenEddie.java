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
@Autonomous(name="blueSpecimen", group="autos")
public class blueSpecimenEddie extends LinearOpMode {
    public static double robotWidth = 8.125;
    public static double robotHeight = 6.78125;
    public static double[] startingPos = {0 - robotWidth, 72 - robotHeight};
    public static double[] preloadPos = {-2 - robotWidth, 35.65625};
    public static double[] firstSamplePos = {-34, 43};
    public static double[] secondSamplePos = {-42.5, 48.5};
    public static double[] thirdSamplePos = {-51.5, 48.5};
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
                .waitSeconds(0.2)
                .afterTime(0.1, new ParallelAction(outtake.initWrist(), outtake.initArm(), outtake.slidesSetBottom(), intake.intakeSample()))
                //First Sample
                .splineTo(new Vector2d(firstSamplePos[0], firstSamplePos[1]), Math.toRadians(225))
                .afterTime(0, new ParallelAction(intake.extendIntake(), intake.lowerIntake()))
                .waitSeconds(0.3)
                .turnTo(Math.toRadians(130))
                .afterTime(0, intake.outtakeSample())
                .waitSeconds(0.4)
                //Second Sample
                .afterTime(0, intake.intakeSample())
                .strafeToLinearHeading(new Vector2d(secondSamplePos[0], secondSamplePos[1]), Math.toRadians(225))
                .waitSeconds(0.3)
                .turnTo(Math.toRadians(115))
                .afterTime(0, intake.outtakeSample())
                .waitSeconds(0.4)
                //Third Sample
                .afterTime(0, intake.intakeSample())
                .strafeToLinearHeading(new Vector2d(thirdSamplePos[0], thirdSamplePos[1]), Math.toRadians(225))
                .waitSeconds(0.3)
                .afterTime(0, intake.retractIntake())
                .turnTo(115)
                .afterTime(0, intake.outtakeSample())
                .waitSeconds(0.3)
                .afterTime(0, outtake.stopSlides())
                .build();

        waitForStart();

        if (opModeIsActive()) {
            Actions.runBlocking(new ParallelAction(
                    trajectory, outtake.updateSlides()
            ));
            saveRobotPos(drive.pose.position.x, drive.pose.position.y, drive.pose.heading.toDouble());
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
