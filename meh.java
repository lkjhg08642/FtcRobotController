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
            double slowMode = 0.5;
            frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * slowMode);
            frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * slowMode);
            bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * slowMode);
            bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * slowMode);
            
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
        //Intake Ramp
            if (gamepad1.dpad_left) {
                intakeServoPos = 0.2;
                intakeServo.setPosition(intakeServoPos);
            }
            if (gamepad1.dpad_right){
                intakeServoPos = 0;
                intakeServo.setPosition(intakeServoPos);
            }
            
        //please help i dont know how to enocder
            if (gamepad1.right_bumper) {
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
            
        //Bucket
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
