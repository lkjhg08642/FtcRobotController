package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "meh", group = "")
public class meh extends LinearOpMode {
    private DcMotor frontLeft;
    private DcMotor bottomLeft;
    private DcMotor bottomRight;
    private DcMotor frontRight;
    private DcMotor IntakeMotor;
    private DcMotor CaroMotor;
    private DcMotor LineMotor;
    Servo intakeServo;
    Servo ah;
    double servoPosition = 0;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.dcMotor.get ("frontLeft");
        bottomLeft = hardwareMap.dcMotor.get("bottomLeft");
        bottomRight = hardwareMap.dcMotor.get("bottomRight");
        frontRight = hardwareMap.dcMotor.get("frontRight");
        IntakeMotor = hardwareMap.dcMotor.get("IntakeMotor");
        CaroMotor = hardwareMap.dcMotor.get("CaroMotor");
        LineMotor = hardwareMap.dcMotor.get("LineMotor");

        intakeServo = hardwareMap.servo.get("intakeServo");
        intakeServo.setPosition(0);

        ah = hardwareMap.servo.get("ah");
        ah.setPosition(0);

        //
        frontRight.setDirection(DcMotor.Direction.REVERSE);
        bottomRight.setDirection(DcMotor.Direction.REVERSE);
        waitForStart();
        while (opModeIsActive()) {
            //slow and fast mode?
            if(gamepad1.left_bumper){
                frontRight.setPower(-gamepad1.right_stick_y*0.5 -gamepad1.right_stick_x*0.5 -gamepad1.left_stick_x*0.5);
                frontLeft.setPower(-gamepad1.right_stick_y*0.5 + gamepad1.right_stick_x*0.5 + gamepad1.left_stick_x*0.5);
                bottomRight.setPower(-gamepad1.right_stick_y*0.5 + gamepad1.right_stick_x*0.5 -gamepad1.left_stick_x*0.5);
                bottomLeft.setPower(-gamepad1.right_stick_y*0.5 - gamepad1.right_stick_x*0.5 + gamepad1.left_stick_x*0.5);
            }
            else{
                frontRight.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x);
                frontLeft.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x);
                bottomRight.setPower(-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x);
                bottomLeft.setPower(-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x);
            }

            //intake outtake
            if(gamepad1.dpad_up){
                IntakeMotor.setPower(-1);
            }
            else{
                IntakeMotor.setPower(0);
            }

            if(gamepad1.dpad_down){
                IntakeMotor.setPower(1);
            }
            else{
                IntakeMotor.setPower(0);
            }
            //carousel
            if(gamepad1.a){
                CaroMotor.setPower(-0.1);
            }
            else{
                CaroMotor.setPower(0);
            }

            //ramp thing
            if (gamepad1.dpad_left) {
                intakeServo.setDirection(Servo.Direction.FORWARD);
                servoPosition = 0.2;
                intakeServo.setPosition(servoPosition);
            }
            if (gamepad1.dpad_right){
                intakeServo.setDirection(Servo.Direction.REVERSE);
                servoPosition = 0;
                intakeServo.setPosition(servoPosition);
            }

            LineMotor.setPower(gamepad1.left_trigger/2);
            LineMotor.setPower(-gamepad1.right_trigger);

            if(gamepad1.y){
                servoPosition = 0.3;
                ah.setPosition(servoPosition);
                sleep(1000);
                servoPosition = 0;
                ah.setPosition(servoPosition);
            }
        }
    }
}