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
    double intakeServoPos = 0;
    double ahServoPos = 0;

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
        //Intake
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
        //Caroseul(I know I cna't speel)
            if(gamepad1.a){
                CaroMotor.setPower(-0.1);
            }
            else{
                CaroMotor.setPower(0);
            }
        //Linear Slide
            if (gamepad1.dpad_left) {
                intakeServoPos = 0.2;
                intakeServo.setPosition(intakeServoPos);
            }
            if (gamepad1.dpad_right){
                intakeServoPos = 0;
                intakeServo.setPosition(intakeServoPos);
            }

            LineMotor.setPower(gamepad1.left_trigger/2);
            LineMotor.setPower(-gamepad1.right_trigger);

            if(gamepad1.y){
                ahServoPos = 0.3;
                ah.setPosition(ahServoPos);
                sleep(1000);
                ahServoPos = 0;
                ah.setPosition(ahServoPos);
            }
        }
    }
}
