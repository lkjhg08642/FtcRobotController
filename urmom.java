package org.firstinspires.ftc.teamcode.IMUstuff;
import com.qualcomm.robotcore.hardware.ColorRangeSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "teleop")
public class urmom extends LinearOpMode {
    Servo intakeServo;
    Servo ah;
    private DcMotor[] allMotors = new DcMotor[4];
    boolean lastDet = false;
    boolean currentDet;
    double haha = 0.69;
    double nice = 0.02;
    @Override
    public void runOpMode() {
        telemetry.addData("started", "");
        telemetry.update();
        long startTime = System.nanoTime();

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
        ColorRangeSensor Det = hardwareMap.get(ColorRangeSensor.class, "Det");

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
        double InDown = 0.33;
        //+0.035

        //old ahPos = 0.5;
        //ahPos is the position it will tilt to when dumping
        double ahPos = 0.67;

        //old ahIn = 0;
        //ahIn is the position the outtake will be at when intaking
        //it is usually tilted down a little but with the new intake that might not be needed
        double ahIn = 0;

        //old ahMid = 0.1
        //ahMid is the position the outtake is when not intaking or dumping to prevent it from falling out
        //when crossing the barrier
        double ahMid = 0.14;

        //alliance pos
        int lineUp = 1350;

        //shared pos
        int lineMid = 400;

        intakeServo.setPosition(InDown);

        boolean changed = false;
        boolean changed1 = false;

        for (DcMotor motor : allMotors){
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        //drift might be better
        caroMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("init complete", "");
        telemetry.update();

        long endTime = System.nanoTime();

        long duration = (endTime - startTime);  //divide by 1000000 to get milliseconds.

        long hm = duration/1000000;

        waitForStart();
        while (opModeIsActive()) {
            telemetry.addData("time", hm);
            double slowMode = 0.55;
            if (gamepad1.left_bumper) {
                frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x - gamepad1.left_stick_x));
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x + gamepad1.left_stick_x));
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x - gamepad1.left_stick_x));
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x + gamepad1.left_stick_x));
            }else if (gamepad1.right_bumper){
                frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x*1.75 - gamepad1.left_stick_x) * 0.4);
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x*1.75 + gamepad1.left_stick_x) * 0.4);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x*1.75 - gamepad1.left_stick_x) * 0.4);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x*1.75 + gamepad1.left_stick_x) * 0.4);
            }else {
                frontRight.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x*1.75 - gamepad1.left_stick_x) * slowMode);
                frontLeft.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x*1.75 + gamepad1.left_stick_x) * slowMode);
                bottomRight.setPower((-gamepad1.right_stick_y + gamepad1.right_stick_x*1.75 - gamepad1.left_stick_x) * slowMode);
                bottomLeft.setPower((-gamepad1.right_stick_y - gamepad1.right_stick_x*1.75 + gamepad1.left_stick_x) * slowMode);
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
            }else if (!gamepad2.dpad_down && !gamepad2.dpad_up){
                ah.setPosition(ahMid);
            }

            if (gamepad2.x) {
                if (gamepad2.dpad_down && gamepad2.x) {
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(-0.6);
                    ah.setPosition(ahIn);
                }else if (gamepad2.dpad_up  && gamepad2.x){
                    intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    intakeMotor.setPower(0.6);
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
                intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                intakeMotor.setPower(gamepad2.left_stick_y / 6);
            }

            if (gamepad2.dpad_left){
                //715
//                caroMotor.setTargetPosition(2385 + caroMotor.getCurrentPosition());
//                caroMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//                caroMotor.setPower(0.85);
//                sleep(1000);
//                caroMotor.setTargetPosition(2520 + caroMotor.getCurrentPosition());
//                caroMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//                caroMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                caroMotor.setPower(haha-nice);
            }else if(gamepad2.dpad_right){
//                caroMotor.setTargetPosition(-2385 + caroMotor.getCurrentPosition());
//                caroMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//                caroMotor.setPower(0.85);
//                sleep(1000);
//                caroMotor.setTargetPosition(-2520 + caroMotor.getCurrentPosition());
//                caroMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
//                caroMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                caroMotor.setPower(-haha-nice);
            }else if (gamepad2.x){
                caroMotor.setPower(0);
            }

            if (gamepad2.left_trigger != 0) {
                Cap.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                if (gamepad2.left_trigger > 0.5){
                    Cap.setPower(gamepad2.left_trigger / 3);
                }else{
                    Cap.setPower(gamepad2.left_trigger / 5);
                }
            }else if (gamepad2.right_trigger != 0) {
                Cap.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                if (gamepad2.right_trigger > 0.5){
                    Cap.setPower(-gamepad2.right_trigger / 3);
                }else{
                    Cap.setPower(-gamepad2.right_trigger / 5);
                }
            }else{
                if (gamepad1.x){
                    Cap.setTargetPosition(1815);
                    //1785
                    Cap.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    Cap.setPower(1);
                }else if(gamepad1.y){
                    Cap.setTargetPosition(1960);
                    //1920
                    Cap.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                    Cap.setPower(1);
                }else{
                    Cap.setPower(0);
                }
            }

            if (gamepad2.a) {
                lineMotor.setTargetPosition(lineUp);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(1);
                lineMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }else if (gamepad2.b) {
                lineMotor.setTargetPosition(0);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(0.6);
            }else if (gamepad2.options){
                lineMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                lineMotor.setPower(-gamepad2.right_stick_y/2);
            }

            //short level
            if (gamepad2.left_bumper) {
                //more?
                lineMotor.setTargetPosition(lineMid);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(1);
                sleep(500);
                ah.setPosition(0.75);
                sleep(700);
                ah.setPosition(ahIn);
                lineMotor.setTargetPosition(0);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(0.5);
            }

            if (gamepad2.share) {
                lineMotor.setTargetPosition(550);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(1);
                sleep(500);
                ah.setPosition(0.75);
                sleep(700);
                ah.setPosition(ahIn);
                lineMotor.setTargetPosition(0);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(0.5);
            }

            //shared defense level
            if (gamepad2.right_bumper){
                //old 1000
                lineMotor.setTargetPosition(850);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(1);
                sleep(500);
                ah.setPosition(0.6);
                sleep(950);
                ah.setPosition(ahIn);
                lineMotor.setTargetPosition(0);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(0.5);
            }

            //revive slides
            if (gamepad2.touchpad) {
                lineMotor.setTargetPosition(lineMotor.getCurrentPosition()+50);
                lineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
                lineMotor.setPower(1);
                lineMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            }

            if (Det.getDistance(DistanceUnit.CM) < 3){
                telemetry.addData("freight", "");
                currentDet = true;
            }else{
                telemetry.addData("no freight", "");
                currentDet = false;
            }

            if (currentDet && !lastDet) {
                if (!gamepad1.isRumbling() || !gamepad2.isRumbling()){
                    telemetry.addData("rumbling", "");
                    gamepad1.rumbleBlips(2);
                    gamepad2.rumbleBlips(2);
                }  // Check for possible overlap of rumbles.
            }
            lastDet = currentDet;

            telemetry.addData("dist", Det.getDistance(DistanceUnit.CM));
            telemetry.addData("cap", Cap.getCurrentPosition());
            telemetry.addData("caro", caroMotor.getCurrentPosition());
            telemetry.addData("fl", frontLeft.getCurrentPosition());
            telemetry.addData("fr", frontRight.getCurrentPosition());
            telemetry.addData("bl", bottomLeft.getCurrentPosition());
            telemetry.addData("br", bottomRight.getCurrentPosition());
            telemetry.update();
        }
    }
}
