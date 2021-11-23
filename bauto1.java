package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "blue: freight, duck, park")
public class bauto1 extends LinearOpMode{
    private DcMotor frontLeft;
    private DcMotor bottomLeft;
    private DcMotor bottomRight;
    private DcMotor frontRight;
    private DcMotor CaroMotor;
    private DcMotor LineMotor;
    Servo ah;

    private int frontRightpos;
    private int frontLeftpos;
    private int bottomRightpos;
    private int bottomleftpos;
    private int liftpos;


    @Override
    public void runOpMode(){
        frontLeft = hardwareMap.dcMotor.get("frontLeft");
        bottomLeft = hardwareMap.dcMotor.get("bottomLeft");
        bottomRight = hardwareMap.dcMotor.get("bottomRight");
        frontRight = hardwareMap.dcMotor.get("frontRight");
        CaroMotor = hardwareMap.dcMotor.get("CaroMotor");
        LineMotor = hardwareMap.dcMotor.get("LineMotor");
        ah = hardwareMap.servo.get("ah");
        ah.setPosition(0);

        frontLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        bottomRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        LineMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        bottomLeft.setDirection(DcMotor.Direction.REVERSE);

        frontLeftpos = 0;
        frontRightpos = 0;
        bottomRightpos = 0;
        bottomleftpos = 0;
        liftpos = 0;

        waitForStart();
        code();
    }

    private void code(){
        move(0,0,0,0,-2000, 1);
        move(500, 500, 500, 500, 0,0.2);
        move(75, 75, 75, 75, 0,0.1);
        move(75,-75,75,-75,0,0.2);
        sleep(4000);
        ah.setPosition(0.5);
        sleep(500);
        ah.setPosition(0);
        move(0,0,0,0,2000, 1);
        sleep(3000);
        move(1400, -1400, 1400, -1400, 0,0.2);

        move(-480, -480, -480, -480, 0,0.1);

        CaroMotor.setPower(0.1);
        sleep(5000);
        CaroMotor.setPower(0);
        move(650, 650, 650, 650, 0,0.2);
        move(300, -300, 300, -300, 0,0.1);
    }
    private void move(int fltarget, int frtarget, int brtarget, int bltarget, int lifttarget, double speed){
        frontLeftpos += fltarget;
        frontRightpos += frtarget;
        bottomRightpos += brtarget;
        bottomleftpos += bltarget;
        liftpos += lifttarget;

        frontLeft.setTargetPosition(frontLeftpos);
        frontRight.setTargetPosition(frontRightpos);
        bottomRight.setTargetPosition(bottomRightpos);
        bottomLeft.setTargetPosition(bottomleftpos);
        LineMotor.setTargetPosition(liftpos);

        frontLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        frontRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bottomLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bottomRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        frontLeft.setPower(speed);
        frontRight.setPower(speed);
        bottomLeft.setPower(speed);
        bottomRight.setPower(speed);
        LineMotor.setPower(speed);

        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
    }
}