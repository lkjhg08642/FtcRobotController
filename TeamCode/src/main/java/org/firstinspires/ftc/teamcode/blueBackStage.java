package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.drive.PigeonConfig;
import org.firstinspires.ftc.teamcode.drive.TwoWheelTrackingLocalizer;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;

import java.util.HashMap;

@Autonomous (name = "blueBackStage")
public class blueBackStage extends LinearOpMode {

    String model = "blue_prop.tflite";
    HashMap<int[], String> coords;
    PropDetection detection;

    double armsDown = 0.1;
    double armsMoving = 0;
    double armsUp = 0.35;
    double slidesUpLow = 1520;
    double slidesDown = 0;
    double intakeClosed = 0.53;
    double intakeDeposit = 0;

    //Declaring Servos and Motors
    Servo arm;
    CRServo intaker;
    Servo intakeControl;
    Servo magnetLifter;

    DcMotorEx lowerSlide;
    DcMotorEx upperSlide;

    DcMotor[] allMotors;

    @Override
    public void runOpMode() throws InterruptedException {

        coords = new HashMap<>();

        coords.put(new int[]{170, 150}, "middle");
        coords.put(new int[]{500, 130}, "left");

        detection = new PropDetection(model, coords, hardwareMap.get(WebcamName.class, "webcam"));


        PigeonConfig drive = new PigeonConfig(hardwareMap);
        TwoWheelTrackingLocalizer locator = new TwoWheelTrackingLocalizer(hardwareMap, drive);

        upperSlide = hardwareMap.get(DcMotorEx.class, "upperSlide");
        lowerSlide = hardwareMap.get(DcMotorEx.class, "lowerSlide");

        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        upperSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        allMotors = new DcMotor[]{upperSlide, lowerSlide};

        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        lowerSlide.setDirection(DcMotor.Direction.REVERSE);

        //Configuring Servos
        arm = hardwareMap.servo.get("arm");
        intaker = hardwareMap.crservo.get("intaker");
        intakeControl = hardwareMap.servo.get("intakeControl");
        magnetLifter = hardwareMap.servo.get("magnetLifter");

        //Init Servo Position
        intakeControl.setPosition(intakeDeposit);
        magnetLifter.setPosition(0);

        Pose2d startingPosition = new Pose2d(-61.5,17, Math.toRadians(0));
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence right = drive.trajectorySequenceBuilder(startingPosition)
            .forward(2.75)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
            .waitSeconds(0.75)
            .splineTo(new Vector2d(-40,10), Math.toRadians(300))
            .back(4)
            //Deposit step
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .UNSTABLE_addTemporalMarkerOffset(0.75, () -> moveSlides(slidesUpLow, 0.825))
            .lineToLinearHeading(new Pose2d(-31, 43, Math.toRadians(90)))
            .waitSeconds(0.5)
            .addTemporalMarker(() -> arm.setPosition(armsUp))
            .lineTo(new Vector2d(-31,53.5))
            //deposit
            .waitSeconds(0.25)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
            .waitSeconds(0.15)
            .back(2.5)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
            .waitSeconds(0.25)
            //park
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .back(4)
            .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
            .strafeTo(new Vector2d(-63, 51.5))
            .addTemporalMarker(() -> arm.setPosition(armsDown))
            .forward(4)
            .build();

        TrajectorySequence middle = drive.trajectorySequenceBuilder(startingPosition)
            .forward(2.75)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
            .waitSeconds(0.75)
            .lineTo(new Vector2d(-35,19))
            .back(4)
            //Moving to deposit
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .UNSTABLE_addTemporalMarkerOffset(0.75, () -> moveSlides(slidesUpLow, 0.825))
            .lineToLinearHeading(new Pose2d(-40, 43, Math.toRadians(90)))
            .waitSeconds(0.5)
            .addTemporalMarker(() -> arm.setPosition(armsUp))
            .lineTo(new Vector2d(-35.5,53.5))
            //deposit
            .waitSeconds(0.25)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
            .waitSeconds(0.15)
            .back(2.5)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
            .waitSeconds(0.25)
            //park
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .back(4)
            .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
            .strafeTo(new Vector2d(-63, 51.5))
            .addTemporalMarker(() -> arm.setPosition(armsDown))
            .forward(4)
            .build();

        TrajectorySequence left = drive.trajectorySequenceBuilder(startingPosition)
                .forward(2.75)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.75)
                .lineTo(new Vector2d(-44,26))
                .back(7.5)
                //Deposit step
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .UNSTABLE_addTemporalMarkerOffset(0.75, () -> moveSlides(slidesUpLow, 0.825))
                .lineToLinearHeading(new Pose2d(-44, 43, Math.toRadians(91)))
                .addTemporalMarker(() -> arm.setPosition(armsUp))
                .lineTo(new Vector2d(-44,53))
                //deposit
                .waitSeconds(0.25)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
                .waitSeconds(0.15)
                .back(2.5)
                .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
                .waitSeconds(0.25)
                //park
                .addTemporalMarker(() -> arm.setPosition(armsMoving))
                .back(4)
                .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
                .strafeTo(new Vector2d(-63, 53))
                .addTemporalMarker(() -> arm.setPosition(armsDown))
                .forward(4)
                .build();



        waitForStart();
        if (opModeIsActive()) {
            String location = detection.locationOfProp();
            if (location != null && location.equals("left")) {
                drive.followTrajectorySequence(left);
//                telemetry.addData("left", pipeline.leftBlue);
//                telemetry.addData("middle", pipeline.middleBlue);
            }
            else if (location != null && location.equals("middle")) {
                drive.followTrajectorySequence(middle);
//                telemetry.addData("left", pipeline.leftBlue);
//                telemetry.addData("middle", pipeline.middleBlue);
            }
            else {
                drive.followTrajectorySequence(right);
//                telemetry.addData("right","");
//                telemetry.addData("left", pipeline.leftBlue);
//                telemetry.addData("middle", pipeline.middleBlue);
            }
            telemetry.update();

//            isCentered(2);
//            sleep(5000);
            //sleep(1000);
            //telemetry.addData("pos", Center_Stage.location);
            telemetry.update();
            sleep(2000);

        }
    }

    public void moveSlides(double moveVal, double power) {
        upperSlide.setTargetPosition((int) moveVal);
        lowerSlide.setTargetPosition((int) moveVal);
        upperSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        lowerSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        upperSlide.setPower(power);
        lowerSlide.setPower(power);
    }
}