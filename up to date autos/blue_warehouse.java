//dumps freight to the side of the shipping hub - blue side warehouse - Work In Progress
package org.firstinspires.ftc.teamcode.auto_cheeses;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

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

@Autonomous(name = "blue warehouse")
public class SWISS_cheese extends LinearOpMode {
    private DcMotorEx frontLeft;
    private DcMotorEx bottomLeft;
    private DcMotorEx bottomRight;
    private DcMotorEx frontRight;
    private DcMotorEx LineMotor;
    private DcMotor IntakeMotor;
    Servo intakeServo;
    Servo ah;

    private int liftpos;

    private DcMotorEx[] allMotors = new DcMotorEx[4];

    /*ADD OTHER COMPONENTS HERE*/


    OpenCvInternalCamera phoneCam;
    FreightFrenzy pipeline;


    int armStartingPos;

    @Override
    public void runOpMode() {
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        bottomLeft = hardwareMap.get(DcMotorEx.class, "bottomLeft");
        bottomRight = hardwareMap.get(DcMotorEx.class, "bottomRight");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        DcMotor intakeMotor = hardwareMap.dcMotor.get("IntakeMotor");

        allMotors = new DcMotorEx[]{frontLeft, frontRight, bottomRight, bottomLeft};

        LineMotor = hardwareMap.get(DcMotorEx.class, "LineMotor");

        DcMotor caroMotor = hardwareMap.dcMotor.get("CaroMotor");
        intakeServo = hardwareMap.servo.get("intakeServo");
        intakeServo.setPosition(0.25);
        ah = hardwareMap.servo.get("ah");
        ah.setPosition(0);

        for (DcMotor motor : allMotors)
        {
            motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        }


        LineMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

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
                //sideways right might work
                //phoneCam.startStreaming(320, 240, OpenCvCameraRotation.SIDEWAYS_LEFT);
                phoneCam.startStreaming(320, 240, OpenCvCameraRotation.SIDEWAYS_RIGHT);
            }

            @Override
            public void onError(int errorCode) {

            }
        });

        /*add other init stuff heres*/
        waitForStart();

        if (opModeIsActive()) {
            sleep(1000);
            telemetry.addData("thing",pipeline.position); //shows position
            telemetry.addData("position", pipeline.avg1);
            telemetry.update();

            int level = 0; //0 is high, 1 is mid, 2 is low
            if(pipeline.position == FreightFrenzy.CapPosition.CAPLEFT){
                level = 0;
            }else if(pipeline.position == FreightFrenzy.CapPosition.CAPMIDDLE){
                level = 1;
            }else if(pipeline.position == FreightFrenzy.CapPosition.CAPRIGHT){
                level = 2;
            }

            //move forward
            strafe(60,"R",200,300);
            move_fb(200,400,350);
            turn(90,"R",400,350);
            move_fb(40,400,350);
            strafe(900,"L",400,2000);
            //strafe(850,"L",,300,2000);
            move_fb(50,300,350);

            switch (level){
                //high
                case 0:
                    move_fb(50,300,250);
                    lift(-700, 1, 1000);
                    ah.setPosition(0.6);
                    sleep(900);
                    ah.setPosition(0);
                    lift(700,1, 0);
                    ah.setPosition(0);
                    sleep(1000);
                    break;
                //mid
                case 1:
                    lift(-1150, 1, 1000);
                    ah.setPosition(0.6);
                    sleep(900);
                    ah.setPosition(0);
                    lift(1150,1, 0);
                    ah.setPosition(0);
                    sleep(1000);
                    break;
                //low
                case 2:
                    lift(-2200, 1, 1000);
                    ah.setPosition(0.6);
                    sleep(900);
                    ah.setPosition(0);
                    lift(2200,1, 0);
                    sleep(1000);
                    break;
            }
            move_fb(-50,300,250);
            strafe(650,"R",700,250);
            move_fb(-1300,700,250);

            //emergency code here
            //turn(90,"R",300,500);
        }
    }


    public void move_fb(int target, int velocity, int sleepTime){
        for (DcMotorEx motor : allMotors){
            motor.setTargetPosition(motor.getCurrentPosition() + target);
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setVelocity(velocity);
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
            motor.setVelocity(velocity);
            index++;
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);
    }
    public void lift(int lifttarget, double speed, int sleepTime){
        liftpos += lifttarget;
        LineMotor.setTargetPosition(liftpos);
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
            motor.setVelocity(velocity);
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
            motor.setVelocity(velocity);
        }
        while(opModeIsActive() && frontRight.isBusy() && frontLeft.isBusy() && bottomLeft.isBusy() && bottomRight.isBusy()){
            idle();
        }
        sleep(sleepTime);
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
        static final Scalar BLUE = new Scalar(0, 0, 255);
        static final Scalar GREEN = new Scalar(0, 255, 0);

        /*Point(x,y) is the place where the top left of the box is set!!*/
        //tweak if u want
        static final Point REGION1_TOPLEFT_ANCHOR_POINT = new Point(10,185);
        static final Point REGION2_TOPLEFT_ANCHOR_POINT = new Point (200,185);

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
        private volatile FreightFrenzy.CapPosition position = FreightFrenzy.CapPosition.CAPRIGHT;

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

            position = FreightFrenzy.CapPosition.CAPRIGHT; // Record our analysis
            if (avg1 <= CAP_THRES && avg2 > CAP_THRES){
                position = FreightFrenzy.CapPosition.CAPLEFT;
            }else if (avg2 <= CAP_THRES && avg1 > CAP_THRES){
                position = FreightFrenzy.CapPosition.CAPMIDDLE;
            }else if(avg1 <= CAP_THRES && avg2 <= CAP_THRES){
                if (avg1 < avg2) {
                    position = FreightFrenzy.CapPosition.CAPLEFT;
                }else if (avg2 < avg1){
                    position = FreightFrenzy.CapPosition.CAPMIDDLE;
                }
            }
            return input;
        }

        public int getAnalysis()
        {
            return avg1;
        }
    }

}
