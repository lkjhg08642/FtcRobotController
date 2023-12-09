package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name="wow teleop")
public class cc_teleop extends OpMode {
    //Setting Lift States
    public enum LiftState{
        LIFT_SLIDES,
        MOVE_ARMS,
        DEPOSIT_PIXEL,
        MOVE_ARMS_BACK,
        LOWER_SLIDES
    }
    LiftState liftState = LiftState.LIFT_SLIDES;

    //Declaring Variables
    double rampUp = 0.3;
    double rampDown = 0;
    double armsDown = 0;
    double armsUp = 0.53;
    double slidesUp = 5000;
    double slidesDown = 0;
    double iio0 = 0;
    double iio1 = 0.1;
    double iio2 = 0.2;
    double iioRelease = 0.3;

    ElapsedTime slidesTimer = new ElapsedTime();
    ElapsedTime armsTimer = new ElapsedTime();

    //Declaring Servos and Motors
    Servo ramp;
    Servo rightArm;
    Servo leftArm;
    Servo iio;

    DcMotorEx topLeft;
    DcMotorEx bottomLeft;
    DcMotorEx topRight;
    DcMotorEx bottomRight;
    DcMotorEx leftSlide;
    DcMotorEx rightSlide;
    DcMotorEx intakeMotor;

    DistanceSensor colorSensor;

    public void init() {
        slidesTimer.reset();

        //Configuring Motors
        topLeft = hardwareMap.get(DcMotorEx.class,"topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class,"bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class,"topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class,"bottomRight");

        leftSlide = hardwareMap.get(DcMotorEx.class,"leftSlide");
        rightSlide = hardwareMap.get(DcMotorEx.class,"rightSlide");

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");

        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        leftSlide.setDirection(DcMotor.Direction.REVERSE);

        leftSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        DcMotor[] allMotors;
        allMotors = new DcMotor[]{topLeft, topRight, bottomRight, bottomLeft};
        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        //Configuring Servos

        ramp = hardwareMap.servo.get("ramp");
        leftArm = hardwareMap.servo.get("leftArm");
        rightArm = hardwareMap.servo.get("rightArm");
        //iio = hardwareMap.servo.get("iio");
        leftArm.setDirection(Servo.Direction.REVERSE);

        //Init Servo Position
        leftArm.setPosition(armsDown);
        rightArm.setPosition(armsDown);
        ramp.setPosition(rampUp);
        //iio.setPosition(iioRelease);

        colorSensor = hardwareMap.get(DistanceSensor.class, "colorSensor");
    }

    public void loop() {
        //Automated Outtaking
        switch (liftState) {
            case LIFT_SLIDES:
                if (gamepad2.dpad_up) {
                    moveSlides(slidesUp, 0.7);
                    slidesTimer.reset();
                    liftState = LiftState.MOVE_ARMS;
                }
                break;
            case MOVE_ARMS:
                if (slidesTimer.seconds() >= 5/*abritrary number */) {
                    leftArm.setPosition(armsUp);
                    rightArm.setPosition(armsUp);
                    liftState = LiftState.DEPOSIT_PIXEL;
                }
                break;
            case DEPOSIT_PIXEL:
                int count = 0;
                if(gamepad2.a) {
                    //Add Code Here (count records the number of pixels dropped

                if (count >= 2) liftState = LiftState.MOVE_ARMS_BACK;
                }
                break;
            case MOVE_ARMS_BACK:
                if(gamepad2.dpad_down) {
                    leftArm.setPosition(armsDown);
                    rightArm.setPosition(armsDown);
                    armsTimer.reset();
                    liftState = LiftState.LOWER_SLIDES;
                }
                break;
            case LOWER_SLIDES:
                if(armsTimer.seconds() >= 5 /* another abitrary number */) {
                    moveSlides(slidesDown, 0.5);
                    liftState = LiftState.LIFT_SLIDES;
                }
                break;

            default:
                // should never be reached, as liftState should never be null
                liftState = LiftState.LIFT_SLIDES;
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
        intakeMotor.setPower(-gamepad2.right_stick_y);
    }

    public void moveSlides(double moveVal, double power) {
        leftSlide.setTargetPosition((int) moveVal);
        rightSlide.setTargetPosition((int) moveVal);
        leftSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftSlide.setPower(power);
        rightSlide.setPower(power);
    }


    public void resetMotorBehavior(){
        leftSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }
}