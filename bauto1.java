package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Blue: Freight, Duck, Park")
public class blue_auto extends LinearOpMode{
    private DcMotorEx frontLeft;
    private DcMotorEx bottomLeft;
    private DcMotorEx bottomRight;
    private DcMotorEx frontRight;
    private DcMotorEx LineMotor;
    private DcMotor CaroMotor;
    Servo intakeServo;
    Servo ah;

    private int frontRightpos;
    private int frontLeftpos;
    private int bottomRightpos;
    private int bottomleftpos;
    private int liftpos;


    @Override
    public void runOpMode(){
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        LineMotor = hardwareMap.get(DcMotorEx.class, "LineMotor");
        CaroMotor = hardwareMap.dcMotor.get("CaroMotor");
        intakeServo = hardwareMap.servo.get("intakeServo");
        intakeServo.setPosition(0.35);
        ah = hardwareMap.servo.get("ah");
        ah.setPosition(0);

        frontLeft.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        frontRight.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        bottomLeft.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        bottomRight.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        LineMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setDirection(DcMotorEx.Direction.REVERSE);
        bottomLeft.setDirection(DcMotorEx.Direction.REVERSE);

        frontLeftpos = 0;
        frontRightpos = 0;
        bottomRightpos = 0;
        bottomleftpos = 0;
        liftpos = 0;

        waitForStart();
        //move to shippng hub
        move(615, 615, 615, 615,500);
        move(100,-100,100,-100,500);
        lift(-2000, 1);
        sleep(1000);
        
        //dump
        ah.setPosition(0.5);
        sleep(500);
        ah.setPosition(0);
        lift(2000,1);
        sleep(1000);
        
        move(1500, -1500, 1500, -1500, 1000);
        sleep(3000);
        move(-450,-450,-450,-450,250);
        
        boolean x=false;
        if (x==false){
            CaroMotor.setPower(0.3);
            sleep(10000);
            CaroMotor.setPower(0);
        }
        
        move(500,500,500,500,250);
        
        ah.setPosition(0);

    }
    private void move(int fltarget, int frtarget, int brtarget, int bltarget, int velocity){
        frontLeftpos += fltarget;
        frontRightpos += frtarget;
        bottomRightpos += brtarget;
        bottomleftpos += bltarget;

        frontLeft.setTargetPosition(frontLeftpos);
        frontRight.setTargetPosition(frontRightpos);
        bottomRight.setTargetPosition(bottomRightpos);
        bottomLeft.setTargetPosition(bottomleftpos);

        frontLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        frontRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bottomLeft.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        bottomRight.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        frontLeft.setVelocity(velocity);
        frontRight.setVelocity(velocity);
        bottomLeft.setVelocity(velocity);
        bottomRight.setVelocity(velocity);

        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
    }
    private void lift(int lifttarget, double speed){
        liftpos += lifttarget;
        LineMotor.setTargetPosition(liftpos);
        LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        LineMotor.setPower(speed);
    }
}
