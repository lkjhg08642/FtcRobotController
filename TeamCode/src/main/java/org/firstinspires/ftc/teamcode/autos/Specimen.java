package org.firstinspires.ftc.teamcode.autos;

import android.content.SharedPreferences;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.ParallelAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.SequentialAction;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.ConstantValues;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.CameraNav;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;

import java.util.ArrayList;
import java.util.LinkedList;
import java.util.List;
import java.util.Queue;

@Config
@Autonomous(name="Specimen", group="autos")
public class Specimen extends LinearOpMode {

    Queue<Double> distanceMeasurements;
    DistanceSensor distance;
    CameraNav camera;
    public static double robotWidth = 8.125;
    public static double robotHeight = 6.78125;
    public static double[] startingPos = {0 - robotWidth, 72 - robotHeight};
    public static double[] preloadPos = {-robotWidth, 38};

    public static double[] getSamplePos = {-40, 12};
    public static double[] firstSamplePos = {-34.85, 43.25};
    public static double[] secondSamplePos = {-43.15, 44.15};
    public static double[] thirdSamplePos = {-51.5, 48.5};
//    public static double[] firstSamplePos = {-45, 21};
//    public static double[] secondSamplePos = {-56, 21};
//    public static double[] thirdSamplePos = {-60.75, 21};
    public static double[] specimenGrabPos = {-34, 60.6};
    public static double[] depositPosOne = {8 - robotWidth, 39.75};
    public static double[] depositPosTwo = {12 - robotWidth, 38.25};
    public static double[] depositPosThree = {14 - robotWidth, 39};

    double xDistanceToSpecimen = 0;

    MecanumDrive drive;

    @Override
    public void runOpMode() throws InterruptedException {
        drive = new MecanumDrive(hardwareMap, new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)));
        ConstantValues.INTAKE_POWER = 1;
        Intake intake = new Intake(hardwareMap);
        Outtake outtake = new Outtake(hardwareMap);

        distanceMeasurements = new LinkedList<>();

        distance = hardwareMap.get(DistanceSensor.class, "distance");

        WebcamName webcam = hardwareMap.get(WebcamName.class, "Webcam 2");
        camera = new CameraNav(webcam, true);

        ElapsedTime distTimer = new ElapsedTime();


        Action intakeTrajectory = drive.actionBuilder(new Pose2d(startingPos[0], startingPos[1], Math.toRadians(90)))
                //Preload
                // an idea vvv
                .afterTime(0, new ParallelAction(outtake.scoreSpecInital()))
                .waitSeconds(0.05)
//                .splineToConstantHeading(new Vector2d(preloadPos[0], preloadPos[1]), Math.toRadians(90))
//                .strafeTo(new Vector2d(preloadPos[0], preloadPos[1]))
                .lineToY(preloadPos[1])
                .afterTime(0, outtake.scoreSpecFinal())
                .afterTime(0.2, outtake.openClaw())
                .waitSeconds(0.4)
                .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist(), outtake.retractOuttake()))
                .waitSeconds(0.1)
                .splineToSplineHeading(new Pose2d(60, 60, Math.toRadians(0)), Math.toRadians(90))
                //First Sample
                .afterDisp(5, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm()))
                .lineToY(preloadPos[1] + 6)
//  --              .setTangent(Math.toRadians(90))
                .splineTo(new Vector2d(preloadPos[0] - 10, preloadPos[1] + 10), Math.toRadians(180))
//                .splineToSplineHeading(new Pose2d(firstSamplePos[0]+8, firstSamplePos[1]+20, Math.toRadians(90)), Math.toRadians(90))
                .afterDisp(14, new ParallelAction(intake.extendIntakeSecondSample(), intake.intakeSample()))
                //First Sample
                .splineTo(new Vector2d(firstSamplePos[0], firstSamplePos[1]), Math.toRadians(230))
                .afterTime(0.75, intake.outtakeSample())
                .turnTo(Math.toRadians(130))
                //Second Sample
                .afterTime(0, intake.intakeSample())
                .afterTime(0.75, intake.extendIntake())
//                .strafeToLinearHeading(new Vector2d(firstSamplePos[0] - 1, firstSamplePos[1] + 1), Math.toRadians(215))
                .turnTo(Math.toRadians(215))
                .afterTime(0.675, intake.outtakeSample())
                //Third Sample
                .turnTo(Math.toRadians(130))
//                .afterTime(0.25, new ParallelAction(intake.extendIntake(), intake.intakeSample()))
//                .strafeToLinearHeading(new Vector2d(secondSamplePos[0], secondSamplePos[1]), Math.toRadians(205))
//                .afterTime(0.25, intake.extendIntakeHalf())
//                .afterTime(0.75, intake.outtakeSample())
//                .turnTo(Math.toRadians(150))
                //First Specimen
                .afterDisp(0, new ParallelAction(intake.retractIntake(), outtake.intakeSpec()/*, intake.stopIntake()*/))
                .strafeToLinearHeading(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] - 8), Math.toRadians(270))
                .strafeTo(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] - 2))
                .afterTime(0, outtake.closeClaw())
                .afterTime(0.15, new ParallelAction(outtake.scoreSpecInital()))
                .waitSeconds(0.075)
                .setTangent(Math.toRadians(0))
//                .splineToSplineHeading(new Pose2d(depositPosOne[0], depositPosOne[1] + 15, Math.toRadians(90)), Math.toRadians(90))
//                .setTangent(Math.toRadians(315))
//                .setReversed(true)
                .strafeToLinearHeading(new Vector2d(depositPosOne[0], depositPosOne[1] - 0.25), Math.toRadians(90))
//                .splineToConstantHeading(new Vector2d(depositPosOne[0], depositPosOne[1] + 5), Math.toRadians(90))
                .afterTime(0, outtake.scoreSpecFinal())
                .afterTime(0.2, new ParallelAction(outtake.openClaw()))
                .waitSeconds(0.25)
//                .lineToY(depositPosOne[1])
//                .lineToY(depositPosOne[1])

                // parking  vv
//                .strafeTo(new Vector2d(specimenGrabPos[0], specimenGrabPos[1]))


                // other code vv
////                .afterTime(0, new ParallelAction(outtake.specimenClaw(), outtake.wallArm(), intake.lowerIntake()))
//                //First Sample
//                .afterDisp(5, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm()))
//                .lineToY(preloadPos[1] + 6)
////  --              .setTangent(Math.toRadians(90))
//                .splineTo(new Vector2d(preloadPos[0] - 10, preloadPos[1] + 10), Math.toRadians(180))
////                .splineToSplineHeading(new Pose2d(firstSamplePos[0]+8, firstSamplePos[1]+20, Math.toRadians(90)), Math.toRadians(90))
//                .afterDisp(14, new ParallelAction(intake.extendIntakeSecondSample(), intake.intakeSample()))
//                //First Sample
//                .splineTo(new Vector2d(firstSamplePos[0], firstSamplePos[1]), Math.toRadians(230))
//                .afterTime(0.75, intake.outtakeSample())
//                .turnTo(Math.toRadians(130))
//                //Second Sample
//                .afterTime(0, intake.intakeSample())
//                .afterTime(0.75, intake.extendIntake())
////                .strafeToLinearHeading(new Vector2d(firstSamplePos[0] - 1, firstSamplePos[1] + 1), Math.toRadians(215))
//                .turnTo(Math.toRadians(215))
//                .afterTime(0.675, intake.outtakeSample())
//                //Third Sample
//                .turnTo(Math.toRadians(130))
////                .afterTime(0.25, new ParallelAction(intake.extendIntake(), intake.intakeSample()))
////                .strafeToLinearHeading(new Vector2d(secondSamplePos[0], secondSamplePos[1]), Math.toRadians(205))
////                .afterTime(0.25, intake.extendIntakeHalf())
////                .afterTime(0.75, intake.outtakeSample())
////                .turnTo(Math.toRadians(150))
//                //First Specimen
//                .afterDisp(0, new ParallelAction(intake.retractIntake(), outtake.intakeSpec()/*, intake.stopIntake()*/))
//                .strafeToLinearHeading(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] - 8), Math.toRadians(270))
//                .strafeTo(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] - 2))
//                .afterTime(0, outtake.closeClaw())
//                .afterTime(0.15, new ParallelAction(outtake.scoreSpecInital()))
//                .waitSeconds(0.075)
//                .setTangent(Math.toRadians(0))
////                .splineToSplineHeading(new Pose2d(depositPosOne[0], depositPosOne[1] + 15, Math.toRadians(90)), Math.toRadians(90))
////                .setTangent(Math.toRadians(315))
////                .setReversed(true)
//                .strafeToLinearHeading(new Vector2d(depositPosOne[0], depositPosOne[1] - 0.25), Math.toRadians(90))
////                .splineToConstantHeading(new Vector2d(depositPosOne[0], depositPosOne[1] + 5), Math.toRadians(90))
//                .afterTime(0, outtake.scoreSpecFinal())
//                .afterTime(0.2, new ParallelAction(outtake.openClaw()))
//                .waitSeconds(0.25)
////                .lineToY(depositPosOne[1])
////                .lineToY(depositPosOne[1])
//                //Second Specimen
//                .lineToY(preloadPos[1] + 10)
//                .afterTime(0.5, new ParallelAction(intake.retractIntake(), outtake.intakeSpec()))
//                .strafeToSplineHeading(new Vector2d(specimenGrabPos[0], specimenGrabPos[1]), Math.toRadians(270))
//                .strafeTo(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] + 6))
//                .afterTime(0, outtake.closeClaw())
//                .afterTime(0.15, new ParallelAction(outtake.slidesSetSpecimen(), outtake.specimenArm(), outtake.specimenWristDeposit()))
//                .waitSeconds(0.125)
//                .setTangent(Math.toRadians(0))
//                .strafeToLinearHeading(new Vector2d(depositPosTwo[0], depositPosTwo[1] + 10), Math.toRadians(90))
////                .splineToConstantHeading(new Vector2d(depositPosOne[0], depositPosOne[1] + 5), Math.toRadians(90))
//                .afterDisp(9.95, new ParallelAction(outtake.openClaw(), outtake.wallArm()))
////                .waitSeconds(0.15)
//                .strafeTo(new Vector2d(depositPosTwo[0], depositPosTwo[1]))
//                .afterTime(0.5, new ParallelAction(outtake.slidesSetBottom(), outtake.wallArm(), outtake.specimenWristIntake(), outtake.specimenClaw()))
//                .strafeToSplineHeading(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] - 6),  Math.toRadians(270))
//                .strafeTo(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] + 4))
//                .afterTime(0, outtake.closeClaw())
//                .afterTime(0.15, new ParallelAction(outtake.slidesSetSpecimen(), outtake.specimenArm(), outtake.specimenWristDeposit()))
//                .waitSeconds(0.15)
//                .setTangent(Math.toRadians(0))
//                .strafeToLinearHeading(new Vector2d(depositPosThree[0], depositPosThree[1] + 10), Math.toRadians(90))
////                .splineToConstantHeading(new Vector2d(depositPosOne[0], depositPosOne[1] + 5), Math.toRadians(90))
//                .afterDisp(9.95, new ParallelAction(outtake.openClaw(), outtake.wallArm()))
//                .strafeTo(new Vector2d(depositPosThree[0], depositPosThree[1]))
//                .afterTime(0.25, new ParallelAction(outtake.slidesSetBottom(), outtake.initArm(), outtake.initWrist()))
//                .setTangent(Math.toRadians(90))
//                .splineTo(new Vector2d(specimenGrabPos[0], specimenGrabPos[1] - 5), Math.toRadians(180), new TranslationalVelConstraint(180), new ProfileAccelConstraint(-180, 100))
////                .lineToY(preloadPos[1] + 10)
//                .afterTime(0, new ParallelAction(outtake.stopSlides(), intake.stopSlides()))
                .build();

        waitForStart();

        if (opModeIsActive()) {
            Actions.runBlocking(new ParallelAction(
                    new SequentialAction(intakeTrajectory/*, firstSpecimen, secondSpecimen*/),
                    outtake.updateSlides(), intake.updateSlides()
            ));
//            Actions.runBlocking(outtake.startSlides());
            //GetFirstSpecimen
//            double currentDistance = 0;
//            telemetry.addData("Wall Dist:", currentDistance);
//            while (distanceMeasurements.size() < 5) {
//                currentDistance = distance.getDistance(DistanceUnit.INCH);
//                if (currentDistance == 0) currentDistance = 20.75;
//                distanceMeasurements.add(currentDistance);
//                if (distanceMeasurements.size() > 5) {
//                    distanceMeasurements.poll();
//                }
//                telemetry.update();
//            }
//            Actions.runBlocking(outtake.raiseHooks());
//            getSpecimenLocations();
//
////            if (xDistanceToSpecimen < 1) specimenGrabPos[0] = secondSamplePos[0] + xDistanceToSpecimen;
//            telemetry.addData("Wall Dist:", currentDistance);
//            telemetry.addData("Determined X Offset:", xDistanceToSpecimen);
//            telemetry.update();
////            sleep(10000);
//            Actions.runBlocking(new ParallelAction(
//                    drive.actionBuilder(drive.pose)
//                            .afterTime(0, outtake.lowerHooks())
//                            .strafeTo(new Vector2d(specimenGrabPos[0], specimenGrabPos[1]-7))
//                            .lineToY(specimenGrabPos[1])
//                            .afterTime(0, outtake.closeClaw())
//                            .afterTime(0.3, new ParallelAction(outtake.slidesSetSpecimen(), outtake.specimenArm(), outtake.specimenWristDeposit()))
//                            .waitSeconds(0.4)
////                            .setTangent(Math.toRadians(270))
//                            .strafeToLinearHeading(new Vector2d(depositPosOne[0], depositPosOne[1] + 15), Math.toRadians(90))
//                            .strafeTo(new Vector2d(depositPosOne[0], depositPosOne[1]))
//                            .waitSeconds(0.05)
//                            //First Sample
//                            .lineToY(preloadPos[1] + 4)
//                            .afterTime(0, new ParallelAction(outtake.slidesSetBottom(), outtake.wallArm(), outtake.specimenWristIntake(), outtake.specimenClaw()))
//                            .strafeToLinearHeading(new Vector2d(specimenGrabPos[0] + 10, secondSamplePos[1]), Math.toRadians(270))
//                            .waitSeconds(0.3)
//                            .afterTime(0, outtake.stopSlides())
//                            .build(),
//                    outtake.updateSlides()
//            ));
//            Actions.runBlocking(outtake.startSlides());
//            //Get Second specimen
//            currentDistance = 0;
//            telemetry.addData("Wall Dist:", currentDistance);
//            while (distanceMeasurements.size() < 5) {
//                currentDistance = distance.getDistance(DistanceUnit.INCH);
//                if (currentDistance == 0) currentDistance = 20.75;
//                distanceMeasurements.add(currentDistance);
//                if (distanceMeasurements.size() > 5) {
//                    distanceMeasurements.poll();
//                }
//                telemetry.addData("Wall Dist:", currentDistance);
//                telemetry.update();
//            }
//            Actions.runBlocking(outtake.raiseHooks());
//            getSpecimenLocations();
////            if (xDistanceToSpecimen < 1) specimenGrabPos[0] = drive.pose.position.x + xDistanceToSpecimen;
//            telemetry.addData("Wall Dist:", currentDistance);
//            telemetry.addData("Determined X Offset:", xDistanceToSpecimen);
//            telemetry.update();
//            Actions.runBlocking(new ParallelAction(
//                    drive.actionBuilder(drive.pose)
//                            .afterTime(0, outtake.lowerHooks())
//                            .strafeTo(new Vector2d(specimenGrabPos[0] + 12, specimenGrabPos[1]-7))
//                            .lineToY(specimenGrabPos[1])
//                            .afterTime(0, outtake.closeClaw())
//                            .afterTime(0.3, new ParallelAction(outtake.slidesSetSpecimen(), outtake.specimenArm(), outtake.specimenWristDeposit()))
//                            .waitSeconds(0.4)
////                            .setTangent(Math.toRadians(270))
//                            .strafeToLinearHeading(new Vector2d(depositPosTwo[0], depositPosTwo[1] + 15), Math.toRadians(90))
//                            .strafeTo(new Vector2d(depositPosTwo[0], depositPosTwo[1]))
//                            .afterTime(0, outtake.openClaw())
//                            .waitSeconds(0.05)
//                            .afterDisp(15, new ParallelAction(outtake.initWrist(), outtake.initArm(), outtake.slidesSetBottom(),intake.lowerIntake()))
//                            .lineToY(depositPosTwo[1] + 5)
//                            .strafeTo(new Vector2d(specimenGrabPos[0], specimenGrabPos[1]))
////                            .strafeToLinearHeading(new Vector2d(specimenGrabPos[0], secondSamplePos[1]), Math.toRadians(270))
////                            .waitSeconds(1.5)
//                            .afterTime(0, outtake.stopSlides())
//                            .build(),
//                    outtake.updateSlides()
//            ));
//
            saveRobotPos(drive.localizer.getPose().position.x, drive.localizer.getPose().position.y, drive.localizer.getPose().heading.toDouble());
//            sleep(1000);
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

    public void getSpecimenLocations() {
        double averageDistance = calculateAverage(distanceMeasurements);

        // Get real-world sample locations from the camera
        List<double[]> detectedSamples = camera.getRealWorldSampleLocations(
                averageDistance,
                Math.toRadians(90) - Math.abs(drive.localizer.getPose().heading.toDouble())
        );

        List<double[]> filtedSamples = new ArrayList<>();
        for (double[] coord : detectedSamples) {
            if (coord[1] < 0) {
                filtedSamples.add(coord);
//                telemetry.addLine(String.format("Sample at (%f, %f, %f)", coord[0], coord[1], coord[2]));
            }
        }

        if (!filtedSamples.isEmpty()) {
            double[] closestSample = filtedSamples.get(0);
            xDistanceToSpecimen = closestSample[0]; // Save x-distance
        } else {
            xDistanceToSpecimen = 0; // No specimen detected, reset to 0
        }
    }
    private double calculateAverage(Queue<Double> measurements) {
        double sum = 0;
        for (double measurement : measurements) {
            sum += measurement;
        }
        return measurements.isEmpty() ? 0 : sum / measurements.size();
    }
}
