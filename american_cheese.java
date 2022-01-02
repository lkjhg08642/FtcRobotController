//blue side duck auto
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

@Autonomous(name = "AMERICAN cheese - blue ducks")
public class american_cheese extends LinearOpMode {
    private DcMotorEx frontLeft;
    private DcMotorEx bottomLeft;
    private DcMotorEx bottomRight;
    private DcMotorEx frontRight;
    private DcMotorEx LineMotor;
    private DcMotor CaroMotor;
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

        allMotors = new DcMotorEx[]{frontLeft, frontRight, bottomRight, bottomLeft};

        LineMotor = hardwareMap.get(DcMotorEx.class, "LineMotor");

        CaroMotor = hardwareMap.dcMotor.get("CaroMotor");
        intakeServo = hardwareMap.servo.get("intakeServo");
        intakeServo.setPosition(0.3);
        ah = hardwareMap.servo.get("ah");
        ah.setPosition(0);

        for (DcMotor motor : allMotors)
        {
            motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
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
                phoneCam.startStreaming(320, 240, OpenCvCameraRotation.SIDEWAYS_LEFT);
            }

            @Override
            public void onError(int errorCode) {

            }
        });

        /*add other init stuff heres*/
        waitForStart();

        /*-----------------------------------------------------------------*/

        if (opModeIsActive()) {
            sleep(1000);
            telemetry.addData("thing",pipeline.position); //shows position
            telemetry.addData("thing", pipeline.avg1);
            telemetry.update();

            int level = 0; //0 is high, 1 is mid, 2 is low
            int repeat = 0;
            while (pipeline.position != FreightFrenzy.CapPosition.CAP && repeat < 3){
                move(230,-230,230,-230,300, 1000);
                level++;
                repeat++;
            }

            switch (level){
                //highest
                case 0:
                    move(-730,730,-730,730,500, 750);
                    break;
                //mid
                case 1:
                    move(-960,960,-960,960,500, 750);
                    break;
                //low
                case 2:
                    move(-1190,1190,-1190,1190,500, 750);
                    break;
            }
            //move forward
            move(600,600,600,600,300, 750);

            switch (level){
                //high
                case 0:
                    lift(-700, 1, 1000);
                    ah.setPosition(0.6);
                    sleep(800);
                    ah.setPosition(0);
                    lift(700,1, 0);
                    ah.setPosition(0);
                    break;
                //mid
                case 1:
                    lift(-1200, 1, 1000);
                    ah.setPosition(0.6);
                    sleep(800);
                    ah.setPosition(0);
                    lift(1200,1, 0);
                    ah.setPosition(0);
                    break;
                //low
                case 2:
                    lift(-2200, 1, 1000);
                    ah.setPosition(0.6);
                    sleep(800);
                    ah.setPosition(0);
                    lift(2200,1, 0);
                    break;
            }

            move_updown(-200, 300, 0);
            move(1500,-1500,1500,-1500,300, 2000);
            move_updown(-170,600,250);
            move_updown(-30,200,0);
            CaroMotor.setPower(0.4);
            sleep(4000);
            move_updown(550, 300, 0);
            move(-575,575,575,-575,700,0);
            move(-200,-200,-200,-200,200,0);

            /*
            move(-230,-230,-230,-230,300, 1000);
            move(-575,575,575,-575,300, 1000);
            move(100,-100,100,-100,300, 1000);
            move(1500,1500,1500,1500,700, 0);
            move(-1150,1150,1150,-1150,300, 0);*/
            /*
            i think what u want to do is:
            check if cap is there using pipeline.position. if not, strafe to next square thing and repeat.
            Once u get the place the cap is in, place the cargo on the corresponding level
            then proceed w what u usually do
            simple right :)
             */

        }
    }
    private void move_updown (int target, int velocity, int sleepTime){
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



    private void move(int fltarget, int frtarget, int brtarget, int bltarget, int velocity, int sleepTime){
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
    private void lift(int lifttarget, double speed, int sleepTime){
        liftpos += lifttarget;
        LineMotor.setTargetPosition(liftpos);
        LineMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        LineMotor.setPower(speed);

        sleep(sleepTime);
    }

    public static class FreightFrenzy extends OpenCvPipeline
    {
        /*
         * An enum to define the skystone position
         */

        public enum CapPosition
        {
            CAP,
            NO_CAP
        }

        /*
         * Some color constants
         */
        static final Scalar BLUE = new Scalar(0, 0, 255);
        static final Scalar GREEN = new Scalar(0, 255, 0);

        /*Point(x,y) is the place where the top left of the box is set!!*/
        //tweak if u want
        static final Point REGION1_TOPLEFT_ANCHOR_POINT = new Point(40,65);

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

        /*
         * Working variables
         */
        Mat region1_Cb;
        Mat YCrCb = new Mat();
        Mat Cb = new Mat();
        int avg1;

        // Volatile since accessed by OpMode thread w/o synchronization
        private volatile CapPosition position = CapPosition.NO_CAP;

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
        }

        @Override
        public Mat processFrame(Mat input)
        {
            inputToCb(input);

            avg1 = (int) Core.mean(region1_Cb).val[0];

            Imgproc.rectangle(
                    input, // Buffer to draw on
                    region1_pointA, // First point which defines the rectangle
                    region1_pointB, // Second point which defines the rectangle
                    BLUE, // The color the rectangle is drawn in
                    2); // Thickness of the rectangle lines


            position = CapPosition.NO_CAP; // Record our analysis
            if(avg1 <= CAP_THRES){
                position = CapPosition.CAP;
            }
            Imgproc.rectangle(
                    input, // Buffer to draw on
                    region1_pointA, // First point which defines the rectangle
                    region1_pointB, // Second point which defines the rectangle
                    GREEN, // The color the rectangle is drawn in
                    -1); // Negative thickness means solid fill
            return input;
        }

        public int getAnalysis()
        {
            return avg1;
        }
    }

}
