package org.firstinspires.ftc.teamcode.cameraclasses;

import android.graphics.Canvas;

import org.opencv.core.MatOfInt;
import org.opencv.core.Point;
import org.opencv.core.Scalar;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import java.util.ArrayList;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.PointF;


import org.opencv.core.Core;
import org.opencv.core.MatOfPoint;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.RotatedRect;
import org.opencv.core.Size;
import org.opencv.imgproc.Imgproc;
import org.opencv.core.Rect;

public class SampleDetector implements VisionProcessor {

    // Internal data structures for storing detected stone data
    private ArrayList<AnalyzedStone> internalStoneList = new ArrayList<>();
    private volatile ArrayList<AnalyzedStone> clientStoneList = new ArrayList<>();

    // Threshold values and color ranges (adjust as needed)
//    private static final Scalar LOWERBLUE = new Scalar(0, 105, 147);
//    private static final Scalar UPPERBLUE = new Scalar(255, 121, 179);
    static final int BLUE_MASK_THRESHOLD = 150;
//    private static final Scalar LOWERRED = new Scalar(0, 171, 97);
//    private static final Scalar UPPERRED = new Scalar(255, 200, 111);
    static final int RED_MASK_THRESHOLD = 170; // 198
    private static final Scalar LOWERYELLOW = new Scalar(0, 133, 17);
    private static final Scalar UPPERYELLOW = new Scalar(255, 192, 65);

    private Mat ycrcbMat = new Mat();
    private Mat yellowThresholdMat = new Mat();
    private Mat blueThresholdMat = new Mat();
    private Mat redThresholdMat = new Mat();

    private Mat morphedBlueThreshold = new Mat();
    private Mat morphedRedThreshold = new Mat();
    private Mat morphedYellowThreshold = new Mat();

    // For Android canvas drawing
    private Paint paint = new Paint();

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
        // Setup processing resources (e.g., initializing Mats and configurations)
        paint.setStyle(Paint.Style.STROKE);
        paint.setStrokeWidth(4);
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        internalStoneList.clear();

        // Convert the frame image to YCrCb color space
        Imgproc.cvtColor(frame, ycrcbMat, Imgproc.COLOR_RGB2YCrCb);

        // Apply color thresholds for yellow, red, and blue
        Core.inRange(ycrcbMat, LOWERYELLOW, UPPERYELLOW, yellowThresholdMat);

        Mat cbMat = new Mat();
        Mat crMat = new Mat();
        Core.extractChannel(ycrcbMat, cbMat, 2); // Cb channel index is 2
        Core.extractChannel(ycrcbMat, crMat, 1); // Cr channel index is 1

        Imgproc.threshold(cbMat, blueThresholdMat, BLUE_MASK_THRESHOLD, 255, Imgproc.THRESH_BINARY);
        Imgproc.threshold(crMat, redThresholdMat, RED_MASK_THRESHOLD, 255, Imgproc.THRESH_BINARY);

        // Apply morphology for noise reduction
        morphMask(yellowThresholdMat, morphedYellowThreshold);
        morphMask(redThresholdMat, morphedRedThreshold);
        morphMask(blueThresholdMat, morphedBlueThreshold);

        // Find and analyze contours for each color
        findAndAnalyzeContours(morphedBlueThreshold, "Blue", frame);
        findAndAnalyzeContours(morphedYellowThreshold, "Yellow", frame);
        filterRedContours(morphedRedThreshold, yellowThresholdMat, frame);

        // Return the detected stones (could be used for telemetry or feedback)
        clientStoneList = new ArrayList<>(internalStoneList);
        return clientStoneList;
    }

//    @Override
//    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
//        // Draw the detected stones on the canvas
//        for (AnalyzedStone stone : internalStoneList) {
//            paint.setColor(getColorForStone(stone.color));
//            canvas.drawRect(stone.x, stone.y, stone.x + (float) stone.width, stone.y + (float) stone.height, paint);
//            canvas.drawText(stone.color + " (" + stone.angle + "°)", stone.x, stone.y - 10, paint);
//        }
//    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        for (AnalyzedStone stone : internalStoneList) {
            // Set the color for the stone based on its detected color
            paint.setColor(getColorForStone(stone.color));

            // Get the four corner points of the rotated rectangle
            Point[] points = new Point[4];
            stone.rotatedRect.points(points);  // Get the corner points of the RotatedRect

            // Convert OpenCV Points to Android PointF and draw lines between them
            PointF[] pointFs = new PointF[4];
            for (int i = 0; i < 4; i++) {
                pointFs[i] = new PointF(
                        //Isabelle found this issue thank you
                        (float) points[i].x * scaleBmpPxToCanvasPx,
                        (float) points[i].y * scaleBmpPxToCanvasPx
                );
            }

            // Draw lines between the points to form the rotated rectangle
            for (int i = 0; i < 4; i++) {
                canvas.drawLine(pointFs[i].x, pointFs[i].y, pointFs[(i + 1) % 4].x, pointFs[(i + 1) % 4].y, paint);
            }

            // Draw the stone's label (color and angle) near the rotated rectangle
            paint.setTextSize(20);
            canvas.drawText(stone.color + " (" + stone.rotatedRect.angle + "°)",
                    (float) stone.rotatedRect.center.x * scaleBmpPxToCanvasPx,
                    (float) (stone.rotatedRect.center.y - 10) * scaleBmpPxToCanvasPx, paint);
        }
    }

    //Getter methods
    public ArrayList<AnalyzedStone> getClientStoneList() {
        return clientStoneList;
    }

    // Helper methods
    private void morphMask(Mat input, Mat output) {
        Mat erodeElement = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(3.5, 3.5));
        Mat dilateElement = Imgproc.getStructuringElement(Imgproc.MORPH_RECT, new Size(6, 6));

        Imgproc.erode(input, output, erodeElement);
        Imgproc.erode(output, output, erodeElement);
        Imgproc.dilate(output, output, dilateElement);
        Imgproc.dilate(output, output, dilateElement);
    }

    private void findAndAnalyzeContours(Mat thresholdMat, String color, Mat input) {
        ArrayList<MatOfPoint> contoursList = new ArrayList<>();
        Imgproc.findContours(thresholdMat, contoursList, new Mat(), Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_NONE);

        for (MatOfPoint contour : contoursList) {
            // Generate the convex hull for the current contour
            MatOfInt hullIndices = new MatOfInt();
            Imgproc.convexHull(contour, hullIndices);

            // Create a new MatOfPoint for the convex hull points
            MatOfPoint hullPoints = new MatOfPoint();
            Point[] contourArray = contour.toArray();
            Point[] hullArray = new Point[hullIndices.rows()];

            // Populate the hull points array
            for (int i = 0; i < hullIndices.rows(); i++) {
                hullArray[i] = contourArray[(int) hullIndices.get(i, 0)[0]];
            }
            hullPoints.fromArray(hullArray);

            analyzeContour(hullPoints, input, color);
        }
    }

    private void analyzeContour(MatOfPoint contour, Mat input, String color) {
        MatOfPoint2f contour2f = new MatOfPoint2f(contour.toArray());
        RotatedRect rotatedRect = Imgproc.minAreaRect(contour2f);

        if (rotatedRect.size.width + rotatedRect.size.height < 120) {
            return; // Ignore small contours
        }

        AnalyzedStone analyzedStone = new AnalyzedStone();

        analyzedStone.rotatedRect = rotatedRect;
        analyzedStone.width = rotatedRect.size.width;
        analyzedStone.height = rotatedRect.size.height;
        analyzedStone.x = (int) rotatedRect.center.x;
        analyzedStone.y = (int) rotatedRect.center.y;
        analyzedStone.angle = rotatedRect.angle;
        analyzedStone.color = color;

        internalStoneList.add(analyzedStone);
    }

    private void filterRedContours(Mat redThresholdMat, Mat yellowMask, Mat input) {
        ArrayList<MatOfPoint> redContours = new ArrayList<>();
        Imgproc.findContours(redThresholdMat, redContours, new Mat(), Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_NONE);

        // Loop through red contours
        for (MatOfPoint contour : redContours) {
            // Get bounding rectangle for the red contour
            Rect boundingRect = Imgproc.boundingRect(contour);

            // Check for overlap with the yellow mask
            Mat region = yellowMask.submat(boundingRect);  // Get the region of the yellow mask overlapping with the red contour

            // Count the number of yellow pixels in the region
            int yellowPixels = Core.countNonZero(region);
            region.release();  // Free the memory used by the submat

            if (yellowPixels > 0) {
                // If overlap is detected, ignore this red contour and move to the next one
                continue;
            }

            // If no overlap, analyze the red contour as usual
            analyzeContour(contour, input, "Red");
        }
    }

    private int getColorForStone(String color) {
        switch (color) {
            case "Blue":
                return Color.BLUE;
            case "Red":
                return Color.RED;
            case "Yellow":
                return Color.YELLOW;
            default:
                return Color.WHITE;
        }
    }
    static public class AnalyzedStone {
        RotatedRect rotatedRect;
        double width;
        double height;
        double angle;
        String color;
        int x;
        int y;

        public int getX() {
            return x;
        }

        public int getY() {
            return y;
        }

        @Override
        public String toString() {
            String format = String.format("(x: %d, y: %d) | (w: %.2f, h: %.2f) | color: %s | angle: %.2f", x, y, width, height, color, angle);
            return format;
        }
    }
}
