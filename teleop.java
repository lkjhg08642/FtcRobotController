package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "ur mom")
public class teleop extends LinearOpMode {
    Servo intakeServo;
    Servo ah;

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

        lineMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lineMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);
        double InUp = 0.1;
        double InDown = 0.17;
        double ahPos = 0.6;
        double ahDown = 0.98;
        //change between 0 and 0.98 idk what will work
        int currpos;
        boolean liftInUse = false;

        intakeServo.setPosition(InDown);
        waitForStart();
        while (opModeIsActive()) {
            double slowMode = 0.5;
            if (gamepad1.left_bumper){
                frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
            }else{
                frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x) * slowMode);
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x) * slowMode);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x) * slowMode);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x) * slowMode);
            }
            if(gamepad1.dpad_up){
                frontRight.setPower(0.2);
                bottomRight.setPower(0.2);
                frontLeft.setPower(0.2);
                bottomLeft.setPower(0.2);
            }
            if(gamepad1.dpad_down){
                frontRight.setPower(-0.2);
                bottomRight.setPower(-0.2);
                frontLeft.setPower(-0.2);
                bottomLeft.setPower(-0.2);
            }
            if(gamepad1.dpad_left){
                frontRight.setPower(0.3);
                bottomRight.setPower(0.3);
                frontLeft.setPower(-0.3);
                bottomLeft.setPower(-0.3);
            }
            if(gamepad1.dpad_right){
                frontRight.setPower(-0.3);
                bottomRight.setPower(-0.3);
                frontLeft.setPower(0.3);
                bottomLeft.setPower(0.3);
            }

            //Carousel
            if (gamepad2.dpad_left) {
                caroMotor.setPower(0.4);
            }
            else if (gamepad2.dpad_right){
                caroMotor.setPower(-0.4);
            }else {
                caroMotor.setPower(0);
            }

            //top level
            if (gamepad2.right_bumper) {
                liftInUse = true;
                ah.setPosition(ahDown);
                lineMotor.setTargetPosition(-2000);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(1);
                sleep(850);
                ah.setPosition(ahPos);
                sleep(500);
                ah.setPosition(ahDown);
                lineMotor.setTargetPosition(0);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(0.5);
                liftInUse = false;
            }

            //short level
            if (gamepad2.left_bumper) {
                liftInUse = true;
                ah.setPosition(ahDown);
                lineMotor.setTargetPosition(-550);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(1);
                sleep(500);
                ah.setPosition(ahPos);
                sleep(850);
                ah.setPosition(ahDown);
                lineMotor.setTargetPosition(0);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(0.5);
                liftInUse = false;
            }

            //Bucket
            if (gamepad2.y) {
                if (frontRight.getPower()== 0 && bottomRight.getPower()==0 && frontLeft.getPower()==0 && bottomLeft.getPower() == 0){
                    ah.setPosition(ahPos);
                    sleep(1000);
                    ah.setPosition(ahDown);
                }
            }
            int min = 0;
            int max = -185;

            currpos = (int) (intakeMotor.getCurrentPosition()%398.296296);

            if (gamepad2.x){
                intakeServo.setPosition(InUp);
            }else{
                if (gamepad2.dpad_up) {
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(1);
                }else if(gamepad2.dpad_down){
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(-0.75);
                    ah.setPosition(ahDown);
                }
                intakeServo.setPosition(InDown);
            }

            if (gamepad2.back){
                intakeMotor.setPower(0);
            }

            //slower intake control
            if (gamepad2.left_stick_y >= 0.1){
                intakeMotor.setPower(gamepad2.left_stick_y/2);
                ah.setPosition(ahDown);
            }

            //arm
            if(gamepad2.left_trigger == 1){
                Cap.setPower(gamepad2.left_trigger/3);
            }else if(gamepad2.left_trigger > 0.05){
                Cap.setPower(gamepad2.left_trigger/5);
            }
            if(gamepad2.right_trigger == 1){
                Cap.setPower(-gamepad2.right_trigger/3);
            }else if(gamepad2.right_trigger > 0.05){
                Cap.setPower(-gamepad2.right_trigger/5);
            }
            if (gamepad2.left_trigger <= 0.05 & gamepad2.right_trigger <= 0.05){
                Cap.setPower(0);
            }

            if (gamepad2.a){
                liftInUse = true;
                ah.setPosition(ahDown);
                lineMotor.setTargetPosition(-2200);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(1);
                lineMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                liftInUse = false;
            }
            if (gamepad2.b){
                liftInUse = true;
                lineMotor.setTargetPosition(0);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(0.5);
                ah.setPosition(0.1);
                liftInUse = false;
            }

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
