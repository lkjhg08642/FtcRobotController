package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "ur mom")
public class urmom extends LinearOpMode {
    Servo intakeServo;
    Servo ah;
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
        ah.setPosition(0);

        allMotors = new DcMotor[]{frontLeft, frontRight, bottomRight, bottomLeft};

        lineMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lineMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Cap.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Cap.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        double InUp = 0.265;
        double InDown = 0.28;
        double ahPos = 0.7;
        double ahDown = 0;
        //change between 0 and 0.98 idk what will work
        int currpos = 0;
        intakeServo.setPosition(InDown);
        waitForStart();
        while (opModeIsActive()) {
            double slowMode = 0.5;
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

            //Carousel

            //could change speed to 0.5
            if (gamepad2.dpad_left) {
                caroMotor.setPower(0.5);
            } else if (gamepad2.dpad_right) {
                caroMotor.setPower(-0.5);
            } else {
                caroMotor.setPower(0);
                caroMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }

            if (gamepad2.y) {
                if (frontRight.getPower() == 0 && bottomRight.getPower() == 0 && frontLeft.getPower() == 0 && bottomLeft.getPower() == 0) {
                    ah.setPosition(ahPos);
                    sleep(1000);
                    ah.setPosition(ahDown);
                }
            }

            if (gamepad2.x) {
                if (gamepad2.dpad_up) {
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(1);
                } else if (gamepad2.dpad_down) {
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(-0.8);
                    ah.setPosition(ahDown);
                }else {
                    if(gamepad2.right_stick_y < -0.5){
                        intakeMotor.setTargetPosition(intakeMotor.getCurrentPosition() - (int)(intakeMotor.getCurrentPosition()%435.7));
                        intakeMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                        intakeMotor.setPower(0.60);
                    }else{
                        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                        intakeMotor.setPower(gamepad2.left_stick_y / 6);
                    }
                }
                intakeServo.setPosition(InDown);
            } else {
                intakeServo.setPosition(InUp);
                ah.setPosition(0.15);
                if(gamepad2.right_stick_y > 0.5){
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(gamepad2.left_stick_y / 6);
                }
            }

            //1145 height for capping
            if (gamepad2.back){
                Cap.setTargetPosition(1778);
                Cap.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Cap.setPower(0.5);
            }else if(gamepad2.start && !gamepad2.x && !gamepad2.b){
                Cap.setTargetPosition(1920);
                Cap.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                Cap.setPower(0.5);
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
            }

            if (gamepad2.right_stick_y > 0){
                lineMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                lineMotor.setPower(gamepad2.right_stick_y/2);
                lineMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }else{
                if (gamepad2.a) {
                    ah.setPosition(ahDown);
                    lineMotor.setTargetPosition(-2200);
                    lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    lineMotor.setPower(1);
                    lineMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                }
                if (gamepad2.b) {
                    lineMotor.setTargetPosition(0);
                    lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    lineMotor.setPower(0.5);
                    ah.setPosition(0.15);
                }
                //top level
                if (gamepad2.right_bumper) {
                    ah.setPosition(ahDown);
                    lineMotor.setTargetPosition(-2000);
                    lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    lineMotor.setPower(1);
                    sleep(850);
                    ah.setPosition(ahPos);
                    sleep(700);
                    ah.setPosition(ahDown);
                    lineMotor.setTargetPosition(0);
                    lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    lineMotor.setPower(0.5);
                }

                //short level
                if (gamepad2.left_bumper) {
                    ah.setPosition(ahDown);
                    //more?
                    lineMotor.setTargetPosition(-925);
                    lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    lineMotor.setPower(1);
                    sleep(500);
                    ah.setPosition(ahPos);
                    sleep(1000);
                    ah.setPosition(ahDown);
                    lineMotor.setTargetPosition(0);
                    lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    lineMotor.setPower(0.5);
                }
            }

            telemetry.addData("cap", Cap.getCurrentPosition());
            telemetry.addData("fl", frontLeft.getCurrentPosition());
            telemetry.addData("fr", frontRight.getCurrentPosition());
            telemetry.addData("br", bottomRight.getCurrentPosition());
            telemetry.addData("bl", bottomLeft.getCurrentPosition());
            telemetry.addData("arm", Cap.getCurrentPosition());
            telemetry.addData("lift", lineMotor.getCurrentPosition());
            telemetry.addData("intakepos", intakeMotor.getCurrentPosition());
            telemetry.addData("intakepos/rotations", currpos);
            telemetry.update();
        }
    }
}
