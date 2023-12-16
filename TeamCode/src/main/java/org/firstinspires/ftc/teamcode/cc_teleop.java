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
    double rampBasePos = 0.3;
    double rampIntakingPos = 0.2;
    double armsDown = 0.01;
    double armsUp = 0.6;
    double slidesUpLow = 240;
    double slidesUpMedium = 480;
    double slidesDown = 0;
    double iio0 = 0;
    double iioRelease = 0.3;
    double slideLocation = 0;
    boolean destinationChosen = false;
    boolean pixelIntaked = false;

    ElapsedTime slidesTimer = new ElapsedTime();
    ElapsedTime armsTimer = new ElapsedTime();

    //Declaring Servos and Motors
    Servo ramp;
    Servo rightArm;
    Servo iio;
    Servo flapper;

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
        topLeft = hardwareMap.get(DcMotorEx.class, "topLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        topRight = hardwareMap.get(DcMotorEx.class, "topRight");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");

        leftSlide = hardwareMap.get(DcMotorEx.class, "leftSlide");
        rightSlide = hardwareMap.get(DcMotorEx.class, "rightSlide");

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");

        topLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        leftSlide.setDirection(DcMotor.Direction.REVERSE);

        leftSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        DcMotor[] allMotors;
        allMotors = new DcMotor[]{topLeft, topRight, bottomRight, bottomLeft, leftSlide, rightSlide};
        for (DcMotor motor : allMotors) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        //Configuring Servos

        ramp = hardwareMap.servo.get("ramp");
        rightArm = hardwareMap.servo.get("rightArm");
        flapper = hardwareMap.servo.get("flapper");
        iio = hardwareMap.servo.get("iio");

        iio.setDirection(Servo.Direction.REVERSE);

        //Init Servo Position
        rightArm.setPosition(armsDown);
        ramp.setPosition(rampBasePos);
        iio.setPosition(0);
        flapper.setPosition(0);

        colorSensor = hardwareMap.get(DistanceSensor.class, "colorSensor");
    }

    public void loop() {
        telemetry.addData("lift state", liftState);
        telemetry.addData("blockerPos", flapper.getPosition());
        telemetry.update();
        //Automated Outtaking
        switch (liftState) {
            case LIFT_SLIDES:
                if (gamepad2.x) {
                    slideLocation = slidesUpMedium;
                    destinationChosen = true;
                } else if (gamepad2.y) {
                    slideLocation = slidesUpLow;
                    destinationChosen = true;
                }
                if (gamepad2.dpad_up && destinationChosen) {
                    moveSlides(slideLocation, 0.7);
                    slidesTimer.reset();
                    liftState = LiftState.MOVE_ARMS;
                }
                break;
            case MOVE_ARMS:
                if (slidesTimer.seconds() >= 1/*abritrary number */) {
                    rightArm.setPosition(armsUp);
                    liftState = LiftState.DEPOSIT_PIXEL;
                }
                break;
            case DEPOSIT_PIXEL:
                int count = 0;
                if (gamepad2.a) {
                    //Add Code Here (count records the number of pixels dropped
                    iio.setPosition(0);
                    liftState = LiftState.MOVE_ARMS_BACK;
                }
                break;
            case MOVE_ARMS_BACK:
                if (gamepad2.dpad_down) {
                    rightArm.setPosition(armsDown);
                    armsTimer.reset();
                    liftState = LiftState.LOWER_SLIDES;
                }
                break;
            case LOWER_SLIDES:
                if (armsTimer.seconds() >= 1.5 /* another abitrary number */) {
                    moveSlides(slidesDown, 0.5);
                    pixelIntaked = false;
                    destinationChosen = false;
                    slideLocation = 0;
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
        intakeMotor.setPower(-gamepad2.right_stick_y * 0.6);

        if (colorSensor.getDistance(DistanceUnit.CM) <= 1 && !pixelIntaked) {
            iio.setPosition(0.7);
            pixelIntaked = true;
        }

        if (gamepad2.b && pixelIntaked) {
            iio.setPosition(0);
            pixelIntaked = false;
            
        }

        if (gamepad2.right_bumper) {
            ramp.setPosition(rampIntakingPos);
            flapper.setPosition(0.38);
        }
        else {
            ramp.setPosition(rampBasePos);
            flapper.setPosition(0);
        }


    }

    public void moveSlides(double moveVal, double power) {
        leftSlide.setTargetPosition((int) moveVal);
        rightSlide.setTargetPosition((int) moveVal);
        leftSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightSlide.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftSlide.setPower(power);
        rightSlide.setPower(power);
    }


    public void resetMotorBehavior() {
        leftSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightSlide.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }
}