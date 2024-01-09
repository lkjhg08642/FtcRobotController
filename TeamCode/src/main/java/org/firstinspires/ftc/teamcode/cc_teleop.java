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
        DEPOSIT_PIXEL,
        MOVE_ARMS_BACK,
        LOWER_SLIDES
    }

    LiftState liftState = LiftState.LIFT_SLIDES;

    //Declaring Variables
    double armsDown = 0;
    double armsUp = 0;
    double slidesUpLow = 0;
    double slidesUpMedium = 0;
    double slidesDown = 0;
    double slideLocation = 0;
    double intakeOpen = 0;
    double intakeClosed = 0;
    boolean pixelIntaked = false;

    ElapsedTime slidesTimer = new ElapsedTime();
    ElapsedTime armsTimer = new ElapsedTime();

    //Declaring Servos and Motors
    Servo rightArm;
    CRServo intaker;
    Servo intakeControl;
    Servo magnetLifter;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx topSlide;
    DcMotorEx bottomSlide;
    DcMotorEx winch;

    //DistanceSensor colorSensor;

    public void init() {
        slidesTimer.reset();

        //Configuring Motors
        topLeft = hardwareMap.get(DcMotorEx.class, "topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class, "topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");

        topSlide = hardwareMap.get(DcMotorEx.class, "topSlide");
        bottomSlide = hardwareMap.get(DcMotorEx.class, "bottomSlide");

        winch = hardwareMap.get(DcMotorEx.class, "winch");


        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        topSlide.setDirection(DcMotor.Direction.REVERSE);

        topSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        topSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bottomSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        DcMotor[] allMotors;
        allMotors = new DcMotor[]{topLeft, topRight, bottomRight, bottomLeft, topSlide, bottomSlide};
        for (DcMotor motor : allMotors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        //Configuring Servos
        //rightArm = hardwareMap.servo.get("rightArm");
        intaker = hardwareMap.crservo.get("intaker");
        intakeControl = hardwareMap.servo.get("intakeControl");
        magnetLifter = hardwareMap.servo.get("magnetLifter");

        //Init Servo Position
        //rightArm.setPosition(armsDown);
        intakeControl.setPosition(0);

        //colorSensor = hardwareMap.get(DistanceSensor.class, "colorSensor");
    }

    public void loop() {
        telemetry.addData("lift state", liftState);

        telemetry.update();
        //Automated Outtaking
        switch (liftState) {
            case LIFT_SLIDES:
                slideLocation = slidesUpLow;
                if (gamepad2.square) slideLocation = slidesUpLow;
                else if (gamepad2.triangle) slideLocation = slidesUpMedium;
                if (gamepad2.dpad_up) {
                    moveSlides(slideLocation, 0.5);
                    slidesTimer.reset();
                    liftState = LiftState.MOVE_ARMS;
                }
                break;

            case MOVE_ARMS:
                if (slidesTimer.seconds() >= 2) {
                    //rightArm.setPosition(armsUp);

                    liftState = LiftState.MOVE_ARMS_BACK;
                }
                break;

            case MOVE_ARMS_BACK:
                if (gamepad2.dpad_down) {
                    //rightArm.setPosition(armsDown);
                    armsTimer.reset();
                    liftState = LiftState.LOWER_SLIDES;
                }
                break;

            case LOWER_SLIDES:
                if (armsTimer.seconds() >= 2) {
                    moveSlides(slidesDown, 0.5);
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
        } else if (gamepad1.left_bumper) {
            //Micro Controls
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.2);
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.2);
        } else {
            //Regular Speed
            topRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.6);
            topLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.6);
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * 0.6);
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * 0.6);
        }
        //Intaking Controls
        intaker.setPower(-gamepad2.right_stick_y * 0.6);

//        if (colorSensor.getDistance(DistanceUnit.CM) <= 1 && !pixelIntaked) {
//            gamepad1.rumble(2000);
//            gamepad2.rumble(2000);
//            pixelIntaked = true;
//        }

        if (gamepad2.left_bumper)
            intakeControl.setPosition(intakeOpen);

        if (gamepad2.right_bumper)
            intakeControl.setPosition(intakeClosed);

        if (gamepad2.dpad_up)
            magnetLifter.setPosition(0.24);

        if(gamepad2.dpad_down)
            magnetLifter.setPosition(0);

        winch.setPower(gamepad2.right_stick_y);
    }

    public void moveSlides(double moveVal, double power) {
        topSlide.setTargetPosition((int) moveVal);
        bottomSlide.setTargetPosition((int) moveVal);
        topSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bottomSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        topSlide.setPower(power);
        bottomSlide.setPower(power);
    }


    public void resetMotorBehavior() {
        topSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }
}