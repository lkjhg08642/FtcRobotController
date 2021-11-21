package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "teleop", group = "")
public class teleop extends LinearOpMode {
    private DcMotor frontLeft;
    private DcMotor bottomLeft;
    private DcMotor bottomRight;
    private DcMotor frontRight;
    private DcMotor IntakeMotor;
    private DcMotor CaroMotor;
    private DcMotor LineMotor;
    Servo intakeServo;
    Servo ah;
    double ahServoPos = 0;


    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.dcMotor.get("frontLeft");
        bottomLeft = hardwareMap.dcMotor.get("bottomLeft");
        bottomRight = hardwareMap.dcMotor.get("bottomRight");
        frontRight = hardwareMap.dcMotor.get("frontRight");
        IntakeMotor = hardwareMap.dcMotor.get("IntakeMotor");
        CaroMotor = hardwareMap.dcMotor.get("CaroMotor");
        LineMotor = hardwareMap.dcMotor.get("LineMotor");
        intakeServo = hardwareMap.servo.get("intakeServo");

        ah = hardwareMap.servo.get("ah");
        ah.setPosition(0);

        LineMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        LineMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        bottomRight.setDirection(DcMotor.Direction.REVERSE);

        intakeServo.setPosition(0.485);
        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.a){
                double slowMode = 0.5;
                frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * slowMode);
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * slowMode);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * slowMode);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * slowMode);
            }
            else if(gamepad.b){
                  frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
            }
            //Intake
            if (gamepad2.dpad_up) {
                IntakeMotor.setPower(-1);
            } else {
                IntakeMotor.setPower(0);
            }
            if (gamepad2.dpad_down) {
                IntakeMotor.setPower(1);
            } else {
                IntakeMotor.setPower(0);
            }

            //Carousel
            if (gamepad2.a) {
                CaroMotor.setPower(0.2);
            }
            else if (gamepad2.b){
                CaroMotor.setPower(-0.2);
            }else {
                CaroMotor.setPower(0);
            }

            //Ramp
            if (gamepad2.dpad_left) {
                intakeServo.setPosition(0.4);
            } else if (gamepad2.dpad_right) {
                intakeServo.setPosition(0.485);
            }

            //top level
            if (gamepad2.right_bumper) {
                LineMotor.setTargetPosition(-1800);
                LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                LineMotor.setPower(0.5);
                sleep(2000);
                ahServoPos = 0.3;
                ah.setPosition(ahServoPos);
                sleep(1000);
                ahServoPos = 0;
                ah.setPosition(ahServoPos);
                LineMotor.setTargetPosition(0);
                LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                LineMotor.setPower(0.5);
            }

            //mid level
            if (gamepad2.left_bumper) {
                LineMotor.setTargetPosition(-1200);
                LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                LineMotor.setPower(0.5);
                sleep(2000);
                ah.setPosition(0.3);
                sleep(1000);
                ah.setPosition(0);
                ah.setPosition(ahServoPos);
                LineMotor.setTargetPosition(0);
                LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                LineMotor.setPower(0.5);
            }

            //Bucket
            if (gamepad2.y) {
                ah.setPosition(0.3);
                sleep(1000);
                ah.setPosition(0);
            }

            //telemetry.addData("ramp pos", intakeServo.getPosition());
            //telemetry.addData("tall boi", LineMotor.getCurrentPosition());
            telemetry.addData("fl", frontLeft.getCurrentPosition());
            telemetry.addData("fr", frontRight.getCurrentPosition());
            telemetry.addData("br", bottomRight.getCurrentPosition());
            telemetry.addData("bl", bottomLeft.getCurrentPosition());
            telemetry.update();
        }
    }
}
