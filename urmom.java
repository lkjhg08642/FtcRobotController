package org.firstinspires.ftc.teamcode.IMUstuff;
import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.bosch.JustLoggingAccelerationIntegrator;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;

@TeleOp(name = "ur new mom")
public class urmom extends LinearOpMode {
    private DcMotor frontLeft;
    private DcMotor bottomLeft;
    private DcMotor bottomRight;
    private DcMotor frontRight;
    //BNO055IMU imu;
    Servo intakeServo;
    Servo ah;
    //private Orientation lastAngles = new Orientation();
    //private double currAngle = 0.0;
    private DcMotor[] allMotors = new DcMotor[4];

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.dcMotor.get("frontLeft");
        DcMotor bottomLeft = hardwareMap.dcMotor.get("bottomLeft");
        DcMotor bottomRight = hardwareMap.dcMotor.get("bottomRight");
        DcMotor frontRight = hardwareMap.dcMotor.get("frontRight");
        DcMotor intakeMotor = hardwareMap.dcMotor.get("IntakeMotor");
        DcMotor caroMotor = hardwareMap.dcMotor.get("CaroMotor");
        DcMotor lineMotor = hardwareMap.dcMotor.get("LineMotor");
        DcMotor Cap = hardwareMap.dcMotor.get("Cap");
        intakeServo = hardwareMap.servo.get("intakeServo");
        ah = hardwareMap.servo.get("ah");

        allMotors = new DcMotor[]{frontLeft, frontRight, bottomRight, bottomLeft};

        lineMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lineMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Cap.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Cap.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);

        //imu stuff
        /*
        BNO055IMU.Parameters parameters = new BNO055IMU.Parameters();
        parameters.angleUnit = BNO055IMU.AngleUnit.DEGREES;
        parameters.accelUnit = BNO055IMU.AccelUnit.METERS_PERSEC_PERSEC;
        parameters.calibrationDataFile = "BNO055IMUCalibrations.json";
        parameters.loggingEnabled = true;
        parameters.loggingTag = "IMU";
        parameters.accelerationIntegrationAlgorithm = new JustLoggingAccelerationIntegrator();
        imu = hardwareMap.get(BNO055IMU.class,"imu");
        imu.initialize(parameters);
        */

        //ramp up and down positions

        //old in up = 0.265
        double InUp = 0.265;
        //old in down = 0.28
        double InDown = 0.315;

        //old ahPos = 0.5;
        //ahPos is the position it will tilt to when dumping
        double ahPos = 0.5;

        //old ahIn = 0;
        //ahIn is the position the outtake will be at when intaking
        //it is usually tilted down a little but with the new intake that might not be needed
        double ahIn = 0;

        //old ahMid = 0.1
        //ahMid is the position the outtake is when not intaking or dumping to prevent it from falling out
        //when crossing the barrier
        double ahMid = 0.2;

        //change to the alliance pos
        int lineUp = 1300;

        //change to shared pos
        int lineMid = 450;

        intakeServo.setPosition(InDown);


        //change to "motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);" if breaking is bad or weird
        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        waitForStart();
        while (opModeIsActive()) {
            double slowMode = 0.6;
            if (gamepad1.left_bumper) {
                for (DcMotor motor : allMotors){
                    motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
                frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
            } else {
                for (DcMotor motor : allMotors){
                    motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
                frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * slowMode);
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * slowMode);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * slowMode);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * slowMode);
            }
            if (gamepad1.dpad_up) {
                frontRight.setPower(0.2);
                bottomRight.setPower(0.2);
                frontLeft.setPower(0.2);
                bottomLeft.setPower(0.2);
            }
            if (gamepad1.dpad_down) {
                frontRight.setPower(-0.2);
                bottomRight.setPower(-0.2);
                frontLeft.setPower(-0.2);
                bottomLeft.setPower(-0.2);
            }
            if (gamepad1.dpad_left) {
                frontRight.setPower(0.3);
                bottomRight.setPower(0.3);
                frontLeft.setPower(-0.3);
                bottomLeft.setPower(-0.3);
            }
            if (gamepad1.dpad_right) {
                frontRight.setPower(-0.3);
                bottomRight.setPower(-0.3);
                frontLeft.setPower(0.3);
                bottomLeft.setPower(0.3);
            }

            if (gamepad2.y){
                ah.setPosition(ahPos);
            }else if (!gamepad2.dpad_down || !gamepad2.dpad_up){
                ah.setPosition(ahMid);
            }

            if (gamepad2.x) {
                if (gamepad2.dpad_up) {
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(0.5);
                } else if (gamepad2.dpad_down) {
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(-0.5);
                    ah.setPosition(ahIn);
                }else {
                    if(gamepad2.left_stick_button){
                        //this part works sometimes
                        //idk why
                        int pos = intakeMotor.getCurrentPosition();
                        intakeMotor.setTargetPosition(pos - (int)(pos%435.7));
                        intakeMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                        intakeMotor.setPower(1);
                        //might be 871.4
//                        while (opModeIsActive() && intakeMotor.getCurrentPosition()%537.7 != 0){
//                            intakeMotor.setPower(0.3);
//                        }
                        intakeMotor.setPower(0);
                    }else{
                        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                        intakeMotor.setPower(gamepad2.left_stick_y / 6);
                    }
                }
                intakeServo.setPosition(InDown);
            }else {
                intakeServo.setPosition(InUp);
                if(gamepad2.right_stick_y > 0.5){
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(gamepad2.left_stick_y / 6);
                }else{
                    intakeMotor.setPower(0);
                }
            }


            //supposed to be automatic carousel
            //change as needed
            if (gamepad2.dpad_left){
                caroMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                caroMotor.setTargetPosition(500);
                caroMotor.setPower(0.3);
                caroMotor.setTargetPosition(2000);
                caroMotor.setPower(0.4);
                caroMotor.setTargetPosition(750);
                caroMotor.setPower(0.6);
            }else if(gamepad2.dpad_right){
                caroMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                caroMotor.setTargetPosition(-500);
                caroMotor.setPower(0.3);
                caroMotor.setTargetPosition(-2000);
                caroMotor.setPower(0.4);
                caroMotor.setTargetPosition(-750);
                caroMotor.setPower(-0.6);
            }else if (gamepad2.back){
                caroMotor.setPower(0);
                caroMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }


            //1145 height for capping
            if(gamepad2.guide){
                if (gamepad2.a){
                    Cap.setTargetPosition(1785);
                    //old is 1778
                    Cap.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    Cap.setPower(0.5);
                }else if(gamepad2.y){
                    Cap.setTargetPosition(1920);
                    Cap.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    Cap.setPower(0.5);
                }
            }else{
                Cap.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                if (gamepad2.left_trigger > 0.05) {
                    Cap.setPower(gamepad2.left_trigger / 5);
                }
                if (gamepad2.right_trigger > 0.05) {
                    Cap.setPower(-gamepad2.right_trigger / 5);
                }
                if (gamepad2.left_trigger <= 0.05 & gamepad2.right_trigger <= 0.05) {
                    Cap.setPower(0);
                }
//
                if (gamepad2.right_stick_y < 0){
                    lineMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    lineMotor.setPower(gamepad2.right_stick_y/2);
                    lineMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                }else{
                    if (gamepad2.a) {
                        ah.setPosition(ahIn);
                        lineMotor.setTargetPosition(lineUp);
                        lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                        lineMotor.setPower(1);
                        lineMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                    }
                    if (gamepad2.b) {
                        lineMotor.setTargetPosition(0);
                        lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                        lineMotor.setPower(0.5);
                        ah.setPosition(ahMid);
                    }

                    //top level
                    if (gamepad2.right_bumper) {
                        ah.setPosition(ahIn);
                        lineMotor.setTargetPosition(lineUp);
                        lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                        lineMotor.setPower(1);
                        sleep(850);
                        ah.setPosition(ahPos);
                        sleep(500);
                        ah.setPosition(ahIn);
                        lineMotor.setTargetPosition(0);
                        lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                        lineMotor.setPower(0.5);
                    }

                    //short level
                    if (gamepad2.left_bumper) {
                        ah.setPosition(ahIn);
                        //more?
                        lineMotor.setTargetPosition(lineMid);
                        lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                        lineMotor.setPower(1);
                        sleep(500);
                        ah.setPosition(ahPos);
                        sleep(500);
                        ah.setPosition(ahIn);
                        lineMotor.setTargetPosition(0);
                        lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                        lineMotor.setPower(0.5);
                    }
                }
            }

            //imu stuff (wip)
            /*
            if (gamepad1.back){
                resetAngles();
            }

            if (gamepad1.x){
                turnTo(45);
            }
            if (gamepad1.b){
                turnTo(-45);
                // or 315
            }
            if (gamepad1.y) {
                turnTo(0);
            }
            */

            //Orientation orientation = imu.getAngularOrientation(AxesReference.EXTRINSIC, AxesOrder.XYZ ,AngleUnit.DEGREES);
            //telemetry.addData("gyro", orientation.firstAngle);
            //
            telemetry.addData("cap", Cap.getCurrentPosition());
            telemetry.addData("fl", frontLeft.getCurrentPosition());
            telemetry.addData("fr", frontRight.getCurrentPosition());
            telemetry.addData("bl", bottomLeft.getCurrentPosition());
            telemetry.addData("br", bottomRight.getCurrentPosition());
            telemetry.addData("arm", Cap.getCurrentPosition());
            telemetry.addData("lift", lineMotor.getCurrentPosition());
            telemetry.addData("intakepos", intakeMotor.getCurrentPosition());
            telemetry.update();
        }
    }
    //imu stuff (wip)
    /*
    public void resetAngles(){
        lastAngles = imu.getAngularOrientation(AxesReference.EXTRINSIC, AxesOrder.XYZ, AngleUnit.DEGREES);
        currAngle = 0;
    }
    //                                                                          since ours are mounted vertically it should be x AxesOder.XYZ
    public double getAngle(){
        Orientation orientation = imu.getAngularOrientation(AxesReference.EXTRINSIC, AxesOrder.XYZ ,AngleUnit.DEGREES);
        double deltaAngle = orientation.firstAngle - lastAngles.firstAngle;

        if (deltaAngle > 180){
            deltaAngle -= 360;
        }else if (deltaAngle <= -180){
            deltaAngle +=360;
        }

        currAngle += deltaAngle;
        lastAngles = orientation;
        telemetry.addData("gyro", orientation.firstAngle);
        return currAngle;
    }

    public void turn(double degrees){
        resetAngles();

        double error = degrees;

        while (opModeIsActive() && Math.abs(error) > 2){
            //if error is less than 0 set to -0.3 else 0.3
            double motorPower = (error < 0 ? -0.5 : 0.5);

            frontLeft.setPower(-motorPower);
            bottomLeft.setPower(-motorPower);
            frontRight.setPower(motorPower);
            bottomRight.setPower(motorPower);
            error = degrees - getAngle();
        }
        frontLeft.setPower(0);
        bottomLeft.setPower(0);
        frontRight.setPower(0);
        bottomRight.setPower(0);
    }

    public void turnTo(double degrees){
        Orientation orientation = imu.getAngularOrientation(AxesReference.EXTRINSIC, AxesOrder.XYZ ,AngleUnit.DEGREES);

        double error = degrees - orientation.firstAngle;

        if (error > 180){
            error -= 360;
        }else if (error < -180){
            error  +=360;
        }

        turn(error);
    }
    */
}