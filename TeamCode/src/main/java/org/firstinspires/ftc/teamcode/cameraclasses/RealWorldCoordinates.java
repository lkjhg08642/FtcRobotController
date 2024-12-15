package org.firstinspires.ftc.teamcode.cameraclasses;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.opencv.calib3d.Calib3d;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.core.MatOfDouble;
import org.opencv.core.MatOfPoint2f;
import org.opencv.core.Point;

public class RealWorldCoordinates {
    private Mat cameraMatrix;
    private MatOfDouble distCoeffs;
    private double fx;
    private double fy;
    private double cx;
    private double cy;

    public RealWorldCoordinates() {
        //System.loadLibrary(Core.NATIVE_LIBRARY_NAME);

        // Intrinsic matrix
        cameraMatrix = getCameraMatrix();
        distCoeffs = new MatOfDouble(0.120988, -0.253336, 0, 0, 0.102445);

        fx = cameraMatrix.get(0, 0)[0];
        fy = cameraMatrix.get(1, 1)[0];
        cx = cameraMatrix.get(0, 2)[0];
        cy = cameraMatrix.get(1, 2)[0];
    }

    public double[] convertToRealWorldCoordinates(double x, double y, double depth) {

//        MatOfPoint2f undistortedPoints = (MatOfPoint2f) undistortPoints(new Point(x, y));
//        Point undistorted = undistortedPoints.toArray()[0];
//        x = undistorted.x;
//        y = undistorted.y;

        double wallX = depth * Math.atan((x - cx) / fx);
        double wallY = depth * Math.atan((y - cy) / fy);

        double objectDepth = Math.sqrt(Math.pow(depth, 2) + Math.pow(wallX, 2) + Math.pow(wallY, 2));

        // Calculate real-world coordinates
        double X = (x - cx) * objectDepth / fx;
        double Y = (y - cy) * objectDepth / fy;

        return new double[]{X, Y, objectDepth};
    }

    public static Mat getCameraMatrix() {
        Mat cameraMatrix = Mat.zeros(3, 3, CvType.CV_64F);

        // Set intrinsic parameters
        cameraMatrix.put(0, 0, 626.909f);  // fx
        cameraMatrix.put(1, 1, 626.909f);  // fy
        cameraMatrix.put(0, 2, 426.007f);  // cx
        cameraMatrix.put(1, 2, 236.834f);  // cy
        cameraMatrix.put(2, 2, 1.0);      // Last element in the matrix

        return cameraMatrix;
    }

    public Mat undistortPoints(Point distortedPoints) {
        MatOfPoint2f undistortedPoints = new MatOfPoint2f();
        Calib3d.undistortPoints(new MatOfPoint2f(distortedPoints), undistortedPoints, cameraMatrix, distCoeffs);
        return undistortedPoints;
    }
}
