
package org.firstinspires.ftc.teamcode.auto;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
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
import org.openftc.easyopencv.OpenCvWebcam;

import javax.crypto.spec.SecretKeySpec;

@Autonomous(name = "lmaflmaaml")
public class autowo extends LinearOpMode {
    private DcMotor frontLeft;
    private DcMotor bottomLeft;
    private DcMotor bottomRight;
    private DcMotor frontRight;

    DcMotor[] Motors = new DcMotor[3];//, bottomRight};

    /*ADD OTHER COMPONENTS HERE*/


    OpenCvInternalCamera phoneCam;
    SkystoneDeterminationPipeline pipeline;

    int waitTime = 350;

    int armStartingPos;

    @Override
    public void runOpMode() {
        /*ADD NAMES OF THESE*/
        frontLeft = hardwareMap.dcMotor.get("");
        bottomLeft = hardwareMap.dcMotor.get("");
        bottomRight = hardwareMap.dcMotor.get("");
        frontRight = hardwareMap.dcMotor.get("");

        /*AND CONFIG OTHER COMPONENTS*/
        //heres or rlly wherever

        //Don't change this stuff
        int cameraMonitorViewId = hardwareMap.appContext.getResources().getIdentifier("cameraMonitorViewId", "id", hardwareMap.appContext.getPackageName());
        phoneCam = OpenCvCameraFactory.getInstance().createInternalCamera(OpenCvInternalCamera.CameraDirection.BACK, cameraMonitorViewId);
        pipeline = new SkystoneDeterminationPipeline();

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

        if (opModeIsActive()) {
            telemetry.addData("thing",pipeline.position); //shows position
            telemetry.update();

            /*
            i think what u want to do is:
            check if cap is there using pipeline.position. if not, strafe to next square thing and repeat.
            Once u get the place the cap is in, place the cargo on the corresponding level
            then proceed w what u usually do
            simple right :)
             */

        }
    }








    public void quad (double flp, double frp, double blp, double brp){
        frontLeft.setPower(flp);
        frontRight.setPower(frp);
        bottomLeft.setPower(blp);
        bottomRight.setPower(brp);
    }

    public void quad (double p){
        frontLeft.setPower(p);
        frontRight.setPower(p);
        bottomLeft.setPower(p);
        bottomRight.setPower(p);
    }


    public static class SkystoneDeterminationPipeline extends OpenCvPipeline
    {
        /*
         * An enum to define the skystone position
         */

        public enum RingPosition
        {
            CAP,
            NO_CAP,
            NONE
        }

        /*
         * Some color constants
         */
        static final Scalar BLUE = new Scalar(0, 0, 255);
        static final Scalar GREEN = new Scalar(0, 255, 0);

        /*Point(x,y) is the place where the top left of the box is set!!*/
        //tweak if u want
        static final Point REGION1_TOPLEFT_ANCHOR_POINT = new Point(15,45);

        //how big box is
        static final int REGION_WIDTH = 90 ;
        static final int REGION_HEIGHT = 80;


        int CAP_THRES = 120;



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
        private volatile RingPosition position = RingPosition.NO_CAP;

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


            position = RingPosition.NO_CAP; // Record our analysis
            if(avg1 <= CAP_THRES){
                position = RingPosition.CAP;
            } else {
                position = RingPosition.NONE;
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
