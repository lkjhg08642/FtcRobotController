package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "wow teleop")
public class cc_teleop extends OpMode {
    //Setting Lift States
    public enum LiftState {
        LIFT_SLIDES,
        MOVE_ARMS,
        INTAKE_MOVING,
        MOVE_ARMS_BACK,
        LOWER_SLIDES,
        INTAKE_DOWN
    }

    LiftState liftState = LiftState.LIFT_SLIDES;

    //Declaring Variables
    double armsDown = 0.1;
    double armsMoving = 0;
    double armsUp = 0.35;
    double slidesUpLow = 570;
    double slidesUpMedium = 670;
    double slidesDown = 0;
    double slideLocation = 0;
    double intakeOpen = 0.31;
    double intakeClosed = 0.51;
    double intakeDeposit = 0;
    boolean pixelDeposited = false;

    ElapsedTime slidesTimer = new ElapsedTime();
    ElapsedTime armsTimer = new ElapsedTime();

    //Declaring Servos and Motors
    Servo arm;
    CRServo intaker;
    Servo intakeControl;
    Servo magnetLifter;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx lowerSlide;
    DcMotorEx upperSlide;
    DcMotorEx winch;

    //DistanceSensor colorSensor;

    public void init() {
        slidesTimer.reset();

        //Configuring Motors
        topLeft = hardwareMap.get(DcMotorEx.class, "topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class, "topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");

        upperSlide = hardwareMap.get(DcMotorEx.class, "upperSlide");
        lowerSlide = hardwareMap.get(DcMotorEx.class, "lowerSlide");

        winch = hardwareMap.get(DcMotorEx.class, "winch");


        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        lowerSlide.setDirection(DcMotor.Direction.REVERSE);

        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        upperSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        DcMotor[] allMotors;
        allMotors = new DcMotor[]{topLeft, topRight, bottomRight, bottomLeft, upperSlide, lowerSlide, winch};
        for (DcMotor motor : allMotors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        //Configuring Servos
        arm = hardwareMap.servo.get("arm");
        intaker = hardwareMap.crservo.get("intaker");
        intakeControl = hardwareMap.servo.get("intakeControl");
        magnetLifter = hardwareMap.servo.get("magnetLifter");

        //Init Servo Position
        arm.setPosition(armsDown);
        intakeControl.setPosition(intakeOpen);
        magnetLifter.setPosition(0);

        //colorSensor = hardwareMap.get(DistanceSensor.class, "colorSensor");
    }

    public void loop() {
        //Automated Outtaking
        switch (liftState) {
            case LIFT_SLIDES:
                slideLocation = slidesUpLow;
                if (gamepad2.square) slideLocation = slidesUpLow;
                else if (gamepad2.triangle) slideLocation = slidesUpMedium;
                if (gamepad2.dpad_up) {
                    arm.setPosition(armsMoving);
                    moveSlides(slideLocation, 0.75);
                    slidesTimer.reset();
                    liftState = LiftState.MOVE_ARMS;
                }
                break;

            case MOVE_ARMS:
                if (slidesTimer.seconds() >= 1) {
                    arm.setPosition(armsUp);
                    liftState = LiftState.INTAKE_MOVING;
                }
                break;

            case INTAKE_MOVING:
                if (gamepad2.dpad_down) {
                    intakeControl.setPosition(intakeClosed);
                    slidesTimer.reset();
                    liftState = LiftState.MOVE_ARMS_BACK;
                }
                break;

            case MOVE_ARMS_BACK:
                if (slidesTimer.seconds() >= 0.35) {
                    arm.setPosition(armsMoving);
                    armsTimer.reset();
                    liftState = LiftState.LOWER_SLIDES;
                }
                break;

            case LOWER_SLIDES:
                if (armsTimer.seconds() >= 1.75) {
                    moveSlides(slidesDown, 0.5);
                    slidesTimer.reset();
                    liftState = LiftState.INTAKE_DOWN;
                }
                break;

            case INTAKE_DOWN:
                if (slidesTimer.seconds() >= 0.5) {
                    arm.setPosition(armsDown);
                    intakeControl.setPosition(intakeOpen);
                    liftState = LiftState.LIFT_SLIDES;
                }

                break;

        }
        // small optimization, instead of repeating ourselves in each
        // lift state case besides LIFT_START for the cancel action,
        // it's just handled here
        //Driver Controls
        if (gamepad1.right_bumper) {
            //Fast Mode
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
        }

        else if (gamepad1.left_bumper) {
            //Micro Controls
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
        }

        else {
            //Regular Speed
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.6);
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.6);
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.6);
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.6);
        }

//        if (colorSensor.getDistance(DistanceUnit.CM) <= 1 && !pixelIntaked) {
//            gamepad1.rumble(2000);
//            gamepad2.rumble(2000);
//            pixelIntaked = true;
//        }

        //Intake Outtake
        if (gamepad2.circle) {
            intakeControl.setPosition(intakeClosed);
        }
        //only run when depositing
        if (gamepad2.x) {
            intakeControl.setPosition(intakeDeposit);
        }
        //Only for driver related errors
        if (gamepad2.square)
            intakeControl.setPosition(intakeOpen);

        intaker.setPower(-gamepad2.left_stick_y);

        //Lifter
        if (gamepad2.left_bumper)
            magnetLifter.setPosition(0.17);

        if (gamepad2.right_bumper)
            magnetLifter.setPosition(0);

        winch.setPower(-Math.abs(gamepad2.right_stick_y));
        telemetry.addData("arm servo pos", arm.getPosition());
        telemetry.addData("lift state", liftState);
        telemetry.update();
    }

    public void moveSlides(double moveVal, double power) {
        upperSlide.setTargetPosition((int) moveVal);
        lowerSlide.setTargetPosition((int) moveVal);
        upperSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        lowerSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        upperSlide.setPower(power);
        lowerSlide.setPower(power);
    }


    public void resetMotorBehavior() {
        upperSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lowerSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }
}