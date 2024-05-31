package org.firstinspires.ftc.teamcode.autos;

import com.acmerobotics.roadrunner.geometry.Pose2d;
import com.acmerobotics.roadrunner.geometry.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.opencv.core.Scalar;
import org.firstinspires.ftc.teamcode.CC_Pipeline;
import org.firstinspires.ftc.teamcode.OpenCVInit;
import org.firstinspires.ftc.teamcode.PropDetection;
import org.firstinspires.ftc.teamcode.drive.PigeonConfig;
import org.firstinspires.ftc.teamcode.drive.TwoWheelTrackingLocalizer;
import org.firstinspires.ftc.teamcode.trajectorysequence.TrajectorySequence;
import org.opencv.core.Point;
import org.opencv.core.Rect;

import java.util.HashMap;

@Autonomous (name = "blueBackStage")
public class blueBackStage extends LinearOpMode {

    String model = "blue_prop.tflite";
    HashMap<int[], String> coords;
    PropDetection detection;

    String outerLocation = "Left";

    CC_Pipeline stuff;
    OpenCVInit newCamera;


    double armsDown = 0.037;
    double armsMoving = 0;
    double armsUp = 0.43;
    double slidesUpLow = 1175; // 750
    double slidesDown = 2;
    double intakeClosed = 0.44;
    double intakeDeposit = 0;

    // road runner/april tag variables
    double posBoardLeft = 44;
    double posBoardMid = 37;
    double posBoardRight = 31.5;
    double posBoardY = 52.75; // 55

    //Declaring Servos and Motors
    Servo arm;
    Servo intakeControl;
    DcMotorEx lowerSlide;
    DcMotorEx upperSlide;

    DcMotor[] allMotors;

    @Override
    public void runOpMode() throws InterruptedException {

        coords = new HashMap<>();

        coords.put(new int[]{150, 150}, "middle");
        coords.put(new int[]{500, 130}, "left");

        detection = new PropDetection(model, coords, hardwareMap.get(WebcamName.class, "webcam"));
        //stuff = new CC_Pipeline("left",
//                                new Rect(new Point(73, 145), new Point(108, 185)),
//                                new Rect(new Point(245, 150), new Point(280, 190)),
//                                new Scalar(0, 0, 80),
//                                new Scalar(85, 115, 255));
        //newCamera = new OpenCVInit(stuff);
        //CC_Pipeline.Location location = stuff.location;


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
        intakeControl = hardwareMap.servo.get("intakeControl");

        //Init Servo Position
        intakeControl.setPosition(intakeDeposit);


        Pose2d startingPosition = new Pose2d(-63.2,17, Math.toRadians(0)); // -61.5
        drive.setPoseEstimate(startingPosition);

        TrajectorySequence right = drive.trajectorySequenceBuilder(startingPosition)
            .forward(2.75) // 2.75
            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
            .waitSeconds(0.25)
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .splineTo(new Vector2d(-40,10), Math.toRadians(300))
            .back(4)
            //Deposit step
            .UNSTABLE_addTemporalMarkerOffset(0.75, () -> moveSlides(slidesUpLow, 0.825))
            .lineToLinearHeading(new Pose2d(-31, 43, Math.toRadians(90)))
            //.waitSeconds(0.15)
            .UNSTABLE_addTemporalMarkerOffset(0.45, () -> arm.setPosition(armsUp))
            .lineTo(new Vector2d(-posBoardRight,posBoardY+0.5))
            //deposit
            .waitSeconds(0.15)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
            .waitSeconds(0.15)
            //park
            .UNSTABLE_addDisplacementMarkerOffset(0.5, () -> intakeControl.setPosition(intakeClosed))
            .back(4)
            .UNSTABLE_addDisplacementMarkerOffset(0, () -> arm.setPosition(armsMoving))
            .UNSTABLE_addDisplacementMarkerOffset(10, () -> moveSlides(slidesDown, 1))
            .strafeTo(new Vector2d(-63, 51.5))//.strafeTo(new Vector2d(-13.5,49.25))
            .forward(10) // 4
            .build();
//            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
//            //park
//            .UNSTABLE_addDisplacementMarkerOffset(0.5, () -> arm.setPosition(armsMoving))
//            .back(4)
//            .UNSTABLE_addTemporalMarkerOffset(0.5, () -> moveSlides(slidesDown, 1))
//            .strafeTo(new Vector2d(-63, 51.5))
//            .forward(10) // 4
//            .build();

        TrajectorySequence middle = drive.trajectorySequenceBuilder(startingPosition)
            .forward(2.75) // 2.75
            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
            .waitSeconds(0.25)
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .lineTo(new Vector2d(-35,18))
            .back(4)
            //Moving to deposit
            .UNSTABLE_addTemporalMarkerOffset(0.75, () -> moveSlides(slidesUpLow, 0.825))
            .lineToLinearHeading(new Pose2d(-40, 43, Math.toRadians(90)))
            //.waitSeconds(0.15)
            .UNSTABLE_addTemporalMarkerOffset(0.45, () -> arm.setPosition(armsUp))
            .lineTo(new Vector2d(-posBoardMid,posBoardY))
            //deposit
            .waitSeconds(0.15)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
            .waitSeconds(0.15)
            //park
            .UNSTABLE_addDisplacementMarkerOffset(0.5, () -> intakeControl.setPosition(intakeClosed))
            .back(4)
            .UNSTABLE_addDisplacementMarkerOffset(0, () -> arm.setPosition(armsMoving))
            .UNSTABLE_addDisplacementMarkerOffset(10, () -> moveSlides(slidesDown, 1))
            .strafeTo(new Vector2d(-63, 51.5))//.strafeTo(new Vector2d(-13.5,49.25))
            .forward(10) // 4
            .build();

        TrajectorySequence left = drive.trajectorySequenceBuilder(startingPosition)
            .forward(2.75) // 2.75
            .addTemporalMarker(() -> intakeControl.setPosition(intakeClosed))
            .waitSeconds(0.25)
            .addTemporalMarker(() -> arm.setPosition(armsMoving))
            .lineTo(new Vector2d(-40,26))
            .back(7.5)
            //Deposit step
            .UNSTABLE_addTemporalMarkerOffset(0.75, () -> moveSlides(slidesUpLow, 0.825))
            .lineToLinearHeading(new Pose2d(-44, 43, Math.toRadians(90)))
            //.waitSeconds(0.15)
            .UNSTABLE_addTemporalMarkerOffset(0.45, () -> arm.setPosition(armsUp))
            .lineTo(new Vector2d(-posBoardLeft,posBoardY))
            //deposit
            .waitSeconds(0.15)
            .addTemporalMarker(() -> intakeControl.setPosition(intakeDeposit))
            .waitSeconds(0.15)
            //park
            .UNSTABLE_addDisplacementMarkerOffset(0.5, () -> intakeControl.setPosition(intakeClosed))
            .back(4)
            .UNSTABLE_addDisplacementMarkerOffset(0, () -> arm.setPosition(armsMoving))
            .UNSTABLE_addDisplacementMarkerOffset(10, () -> moveSlides(slidesDown, 1))
            .strafeTo(new Vector2d(-63, 51.5))//.strafeTo(new Vector2d(-13.5,49.25))
            .forward(10) // 4
            .build();

        waitForStart();
        if (opModeIsActive()) {
            String location = detection.locationOfProp();
            telemetry.addData("location", location);
            telemetry.update();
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