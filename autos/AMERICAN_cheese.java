//dumps freight on the side of the shipping hub so the alliance robot has room - duck blue side
package org.firstinspires.ftc.teamcode.auto_cheeses;

import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.teamcode.IMUstuff.TurnPIDController;
import org.opencv.core.Core;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.Rect;
import org.opencv.core.Scalar;
import org.opencv.imgproc.Imgproc;
import org.openftc.easyopencv.OpenCvCamera;
import org.openftc.easyopencv.OpenCvCameraFactory;
import org.openftc.easyopencv.OpenCvCameraRotation;
import org.openftc.easyopencv.OpenCvInternalCamera;
import org.openftc.easyopencv.OpenCvPipeline;

@Autonomous(name = "2 blue duck")
public class AMERICAN_cheese extends LinearOpMode {
    private DcMotorEx frontLeft;
    private DcMotorEx bottomLeft;
    private DcMotorEx bottomRight;
    private DcMotorEx frontRight;
    private DcMotorEx LineMotor;
    Servo intakeServo;
    Servo ah;
    BNO055IMU imu;
    private Orientation lastAngles = new Orientation();
    private double currAngle = 0.0;
    private int liftpos;

    private DcMotorEx[] allMotors = new DcMotorEx[4];

    /*ADD OTHER COMPONENTS HERE*/


    OpenCvInternalCamera phoneCam;
    FreightFrenzy pipeline;


    @Override
    public void runOpMode() {
        //
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        DcMotor CaroMotor = hardwareMap.dcMotor.get("CaroMotor");

        allMotors = new DcMotorEx[]{frontLeft, frontRight, bottomRight, bottomLeft};

        LineMotor = hardwareMap.get(DcMotorEx.class, "LineMotor");
        intakeServo = hardwareMap.servo.get("intakeServo");
        intakeServo.setPosition(0.25);
        ah = hardwareMap.servo.get("ah");
        ah.setPosition(0);

        for (DcMotor motor : allMotors)
        {
            motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }


        LineMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setDirection(DcMotorEx.Direction.REVERSE);
        bottomLeft.setDirection(DcMotorEx.Direction.REVERSE);

        /*AND CONFIG OTHER COMPONENTS*/
        //heres or rlly wherever

        //Don't change this stuff
        int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        phoneCam = OpenCvCameraFactory.getInstance().createInternalCamera(OpenCvInternalCamera.CameraDirection.BACK, cameraMonitorViewId);
        pipeline = new FreightFrenzy();

        phoneCam.setPipeline(pipeline);


        phoneCam.setViewportRenderingPolicy(OpenCvCamera.ViewportRenderingPolicy.OPTIMIZE_VIEW);

        phoneCam.openCameraDeviceAsync(new OpenCvCamera.AsyncCameraOpenListener() {
            @Override
            public void onOpened() {
                phoneCam.startStreaming(320, 240, OpenCvCameraRotation.SIDEWAYS_RIGHT);
            }

            @Override
            public void onError(int errorCode) {

            }
        });
        int level = 0; //0 is high, 1 is mid, 2 is low
        waitForStart();

        /*-----------------------------------------------------------------*/

        if (opModeIsActive()) {
            sleep(1000);
            telemetry.addData("thing",pipeline.position); //shows position
            telemetry.addData("position", pipeline.avg1);
            telemetry.update();


            if(pipeline.position == FreightFrenzy.CapPosition.CAPLEFT){
                level = 0;
            }else if(pipeline.position == FreightFrenzy.CapPosition.CAPMIDDLE){
                level = 1;
            }else if(pipeline.position == FreightFrenzy.CapPosition.CAPRIGHT){
                level = 2;
            }

            switch (level){
                //low
                case 0:
                    lift(450, 1, 0);
                    break;
                //mid
                case 1:
                    lift(875, 1, 0);
                    break;
                case 2:
                    lift(1300, 1, 0);
                    break;
            }

//            move(400, 400, 400, 400, 400, 2000);
//            move(700, -700, 700, -700, 400, 2000);

            move(1400, -400, 1400, -400, 200, 3000);

            //move(1300, -300, -300, 1300, 400, 2000);

            move_fb(-300,400,300);

            CaroMotor.setPower(0.45);
            sleep(4000);
            CaroMotor.setPower(0);

            //move away
            move_fb(200, 400, 300);

            //line up on wall
//            strafe(250, "R", 600,250);
//            strafe(300,"L", 600, 500);


            //leave carousel
            move_fb(675,400,500);
            turn(90,"L",500,500);
            move_fb(650,400,500);
            move_fb(75,100,250);

            dump();
            lift(0, 1, 0);

            //move into storage unit
//            move(-900, -900, -900, -900, 500, 500);
//            move(-300, 300, -300, 300, 500, 500);

            move(-1300, -500, -1300, -500, 500, 1000);
        }
    }

    public void resetAngles(){
        lastAngles = imu.getAngularOrientation(AxesReference.EXTRINSIC, AxesOrder.ZYX, AngleUnit.DEGREES);
        currAngle = 0;
    }

    public double getAngle(){
        Orientation orientation = imu.getAngularOrientation(AxesReference.EXTRINSIC, AxesOrder.XYZ, AngleUnit.DEGREES);
        double deltaAngle = orientation.firstAngle - lastAngles.firstAngle;

        if (deltaAngle > 180){
            deltaAngle -= 360;
        }else if (deltaAngle <= -180){
            deltaAngle +=360;
        }

        currAngle += deltaAngle;
        lastAngles = orientation;
        telemetry.addData("gyro", orientation.firstAngle);
        return currAngle;
    }

    //relative to field
    public double getAbsoluteAngle(){
        return imu.getAngularOrientation(
                AxesReference.INTRINSIC, AxesOrder.XYZ, AngleUnit.DEGREES
        ).firstAngle;
    }

    //counter clock wise
    public void turn(double degrees){
        resetAngles();

        double error = degrees;

        while (opModeIsActive() && Math.abs(error) > 2){
            //if error is less than 0 set to -0.3 else 0.3

            double motorPower = (error < 0 ? -0.5 : 0.5);

            frontLeft.setPower(-motorPower);
            bottomLeft.setPower(-motorPower);
            frontRight.setPower(motorPower);
            bottomRight.setPower(motorPower);
            error = degrees - getAngle();
            //how far away from target
            telemetry.addData("error", error);
        }
        frontLeft.setPower(0);
        bottomLeft.setPower(0);
        frontRight.setPower(0);
        bottomRight.setPower(0);
    }

    //turns robot to the value
    public void turnTo(double degrees){
        Orientation orientation = imu.getAngularOrientation(AxesReference.EXTRINSIC, AxesOrder.XYZ, AngleUnit.DEGREES);

        double error = degrees - orientation.firstAngle;

        if (error > 180){
            error -= 360;
        }else if (error < -180){
            error  +=360;
        }

        turn(error);
    }

    //tune PID coefficients
    public void turnToPID(double targetAngle){
        TurnPIDController pid = new TurnPIDController(targetAngle, 0, 0, 0);
        while (opModeIsActive() && Math.abs(targetAngle - getAbsoluteAngle()) > 1){
            double motorPower = pid.update(getAbsoluteAngle());
            frontLeft.setPower(-motorPower);
            bottomLeft.setPower(-motorPower);
            frontRight.setPower(motorPower);
            bottomRight.setPower(motorPower);
        }
        frontLeft.setPower(0);
        bottomLeft.setPower(0);
        frontRight.setPower(0);
        bottomRight.setPower(0);
    }

    public void turnPID(double degrees) {
        turnToPID (degrees + getAbsoluteAngle());
    }


    public void move_fb(int target, int velocity, int sleepTime){
        for (DcMotorEx motor : allMotors){
            motor.setTargetPosition(motor.getCurrentPosition() + target);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(motor.getTargetPosition() - motor.getCurrentPosition());
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);
    }
    public void move(int fltarget, int frtarget, int brtarget, int bltarget, int velocity, int sleepTime){
        int[] targets = {fltarget, frtarget, brtarget, bltarget};

        int index = 0;
        for (DcMotorEx motor : allMotors){
            motor.setTargetPosition(motor.getCurrentPosition() + targets[index]);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(motor.getTargetPosition() - motor.getCurrentPosition());
            index++;
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);
    }
    public void lift(int lifttarget, double speed, int sleepTime){
        LineMotor.setTargetPosition(lifttarget);
        LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        LineMotor.setPower(speed);
        sleep(sleepTime);
    }

    double oneDegree = 5.6;
    public void turn(int degrees, String direction, int velocity, int sleepTime){
        if (direction.equals("L")){
            frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + (int) (-degrees*oneDegree));
            frontRight.setTargetPosition(frontRight.getCurrentPosition() + (int) (degrees*oneDegree));
            bottomLeft.setTargetPosition(bottomLeft.getCurrentPosition() + (int) (-degrees*oneDegree));
            bottomRight.setTargetPosition(bottomRight.getCurrentPosition() + (int) (degrees*oneDegree));
        }else{
            frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + (int) (degrees*oneDegree));
            frontRight.setTargetPosition(frontRight.getCurrentPosition() + (int) (-degrees*oneDegree));
            bottomLeft.setTargetPosition(bottomLeft.getCurrentPosition() + (int) (degrees*oneDegree));
            bottomRight.setTargetPosition(bottomRight.getCurrentPosition() + (int) (-degrees*oneDegree));
        }
        for (DcMotorEx motor : allMotors){
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(motor.getTargetPosition() - motor.getCurrentPosition());
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);

    }
    public void strafe(int distance, String direction, int velocity, int sleepTime){
        if (direction.equals("L")){
            frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + (-distance));
            frontRight.setTargetPosition(frontRight.getCurrentPosition() + distance);
            bottomLeft.setTargetPosition(bottomLeft.getCurrentPosition() + distance);
            bottomRight.setTargetPosition(bottomRight.getCurrentPosition() + (-distance));
        }else{
            frontLeft.setTargetPosition(frontLeft.getCurrentPosition() + distance);
            frontRight.setTargetPosition(frontRight.getCurrentPosition() + (-distance));
            bottomLeft.setTargetPosition(bottomLeft.getCurrentPosition() + (-distance));
            bottomRight.setTargetPosition(bottomRight.getCurrentPosition() + distance);
        }

        for (DcMotorEx motor : allMotors){
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(motor.getTargetPosition() - motor.getCurrentPosition());
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);
    }
    public void dump(){
        ah.setPosition(0.6);
        sleep(900);
        ah.setPosition(0);
    }

    public static class FreightFrenzy extends OpenCvPipeline
    {
        /*
         * An enum to define position
         */

        public enum CapPosition
        {
            CAPLEFT,
            CAPMIDDLE,
            CAPRIGHT
        }

        /*
         * Some color constants
         */
        static final Scalar BLUE = new Scalar(65, 135, 245);

        /*Point(x,y) is the place where the top left of the box is set!!*/
        //tweak if u want
        static final Point REGION1_TOPLEFT_ANCHOR_POINT = new Point(10,180);
        static final Point REGION2_TOPLEFT_ANCHOR_POINT = new Point (200,180);

        //how big box is
        static final int REGION_WIDTH = 45;
        static final int REGION_HEIGHT = 35;


        int CAP_THRES = 123;


        Point region1_pointA = new Point(
                REGION1_TOPLEFT_ANCHOR_POINT.x,
                REGION1_TOPLEFT_ANCHOR_POINT.y);
        Point region1_pointB = new Point(
                REGION1_TOPLEFT_ANCHOR_POINT.x + REGION_WIDTH,
                REGION1_TOPLEFT_ANCHOR_POINT.y + REGION_HEIGHT);

        Point region2_pointA = new Point(
                REGION2_TOPLEFT_ANCHOR_POINT.x,
                REGION2_TOPLEFT_ANCHOR_POINT.y);
        Point region2_pointB = new Point(
                REGION2_TOPLEFT_ANCHOR_POINT.x + REGION_WIDTH,
                REGION2_TOPLEFT_ANCHOR_POINT.y + REGION_HEIGHT);
        /*
         * Working variables
         */
        Mat region1_Cb,region2_Cb;
        Mat YCrCb = new Mat();
        Mat Cb = new Mat();
        int avg1,avg2;

        // Volatile since accessed by OpMode thread w/o synchronization
        private volatile CapPosition position = CapPosition.CAPRIGHT;

        /*
         * This function takes the RGB frame, converts to YCrCb,
         * and extracts the Cb channel to the 'Cb' variable
         */
        void inputToCb(Mat input)
        {
            Imgproc.cvtColor(input, YCrCb, Imgproc.COLOR_RGB2YCrCb);
            Core.extractChannel(YCrCb, Cb, 1);
        }

        @Override
        public void init(Mat firstFrame)
        {
            inputToCb(firstFrame);

            region1_Cb = Cb.submat(new Rect(region1_pointA, region1_pointB));
            region2_Cb = Cb.submat(new Rect(region2_pointA, region2_pointB));
        }

        @Override
        public Mat processFrame(Mat input)
        {
            inputToCb(input);

            avg1 = (int) Core.mean(region1_Cb).val[0];
            avg2 = (int) Core.mean(region2_Cb).val[0];

            Imgproc.rectangle(
                    input, // Buffer to draw on
                    region1_pointA, // First point which defines the rectangle
                    region1_pointB, // Second point which defines the rectangle
                    BLUE, // The color the rectangle is drawn in
                    2); // Thickness of the rectangle lines

            Imgproc.rectangle(
                    input, // Buffer to draw on
                    region2_pointA, // First point which defines the rectangle
                    region2_pointB, // Second point which defines the rectangle
                    BLUE, // The color the rectangle is drawn in
                    2); // Negative thickness means solid fill

            position = CapPosition.CAPRIGHT; // Record our analysis
            if (avg1 <= CAP_THRES && avg2 > CAP_THRES){
                position = CapPosition.CAPLEFT;
            }else if (avg2 <= CAP_THRES && avg1 > CAP_THRES){
                position = CapPosition.CAPMIDDLE;
            }else{
                position = CapPosition.CAPRIGHT;
            }
            return input;
        }

        public int getAnalysis()
        {
            return avg1;
        }
    }

}
