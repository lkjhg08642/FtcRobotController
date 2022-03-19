package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "teleop")
public class urmom extends LinearOpMode {
    private DcMotor frontLeft;
    private DcMotor bottomLeft;
    private DcMotor bottomRight;
    private DcMotor frontRight;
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
        //ColorRangeSensor Det = hardwareMap.get(ColorRangeSensor.class, "Det");

        allMotors = new DcMotor[]{frontLeft, frontRight, bottomRight, bottomLeft};

        lineMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lineMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Cap.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Cap.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        caroMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        caroMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);

        //ramp up and down positions

        //old in up = 0.265
        double InUp = 0.265;
        //old in down = 0.28
        double InDown = 0.3;

        //old ahPos = 0.5;
        //ahPos is the position it will tilt to when dumping
        double ahPos = 0.65;

        //old ahIn = 0;
        //ahIn is the position the outtake will be at when intaking
        //it is usually tilted down a little but with the new intake that might not be needed
        double ahIn = 0;

        //old ahMid = 0.1
        //ahMid is the position the outtake is when not intaking or dumping to prevent it from falling out
        //when crossing the barrier
        double ahMid = 0.12;

        //change to the alliance pos
        int lineUp = 1350;

        //change to shared pos
        int lineMid = 375;

        intakeServo.setPosition(InDown);


        //change to "motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);" if breaking is bad or weird
        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        caroMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        waitForStart();
        while (opModeIsActive()) {
            double slowMode = 0.55;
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

//            if (Det.getDistance(DistanceUnit.CM) < 3){
//                telemetry.addData("freight", "");
//            }else{
//                telemetry.addData("no freight", "");
//            }

            if (gamepad2.y){
                ah.setPosition(ahPos);
            }else if (!gamepad2.dpad_down && !gamepad2.dpad_up){
                ah.setPosition(ahMid);
            }

            if (gamepad2.x) {
                if (gamepad2.dpad_up) {
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(0.6);
                    ah.setPosition(ahIn);
                } else if (gamepad2.dpad_down) {
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(-0.6);
                    ah.setPosition(ahIn);
                }else {
                    if(gamepad2.left_stick_button){
                        //this part works sometimes
                        //idk why
                        intakeMotor.setTargetPosition(intakeMotor.getCurrentPosition() - (int)(intakeMotor.getCurrentPosition()%435.7));
                        intakeMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                        intakeMotor.setPower(1);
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
                caroMotor.setTargetPosition(3600 + caroMotor.getCurrentPosition());
                caroMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                caroMotor.setPower(1);
            }else if(gamepad2.dpad_right){
                caroMotor.setTargetPosition(-3600 + caroMotor.getCurrentPosition());
                caroMotor.setPower(1);
                caroMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }else if (gamepad2.x){
                caroMotor.setPower(0);
            }


            if (gamepad2.left_trigger > 0.05) {
                Cap.setPower(gamepad2.left_trigger / 5);
            }
            if (gamepad2.right_trigger > 0.05) {
                Cap.setPower(-gamepad2.right_trigger / 5);
            }
            if (gamepad2.left_trigger <= 0.05 & gamepad2.right_trigger <= 0.05) {
                Cap.setPower(0);
            }

            if (gamepad2.a) {
                lineMotor.setTargetPosition(lineUp);
                lineMotor.setPower(1);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }else if (gamepad2.b) {
                lineMotor.setTargetPosition(0);
                lineMotor.setPower(0.5);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }else if (gamepad2.right_stick_y < -0.1){
                lineMotor.setPower(-gamepad2.right_stick_y/2);
            }

            //top level
            if (gamepad2.right_bumper) {
                lineMotor.setTargetPosition(lineUp);
                lineMotor.setPower(1);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                sleep(850);
                ah.setPosition(ahPos);
                sleep(500);
                ah.setPosition(ahIn);
                lineMotor.setTargetPosition(0);
                lineMotor.setPower(0.5);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }

            //short level
            if (gamepad2.left_bumper) {
                //more?
                lineMotor.setTargetPosition(lineMid);
                lineMotor.setPower(1);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                sleep(500);
                ah.setPosition(0.7);
                sleep(700);
                ah.setPosition(ahIn);
                lineMotor.setTargetPosition(0);
                lineMotor.setPower(0.5);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }

            //shared defense level
            if (gamepad2.back){
                lineMotor.setTargetPosition(700);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(1);
                sleep(500);
                ah.setPosition(0.65);
                sleep(700);
                ah.setPosition(ahIn);
                lineMotor.setTargetPosition(0);
                lineMotor.setPower(0.5);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }

            //telemetry.addData("dist", Det.getDistance(DistanceUnit.CM));
            telemetry.addData("cap", Cap.getCurrentPosition());
            telemetry.addData("caro", caroMotor.getCurrentPosition());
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
}
