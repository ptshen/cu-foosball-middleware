
#include <iostream>
#include <vector>
#include <cmath>
#include <thread>
#include <chrono>
#include <atomic>
#include <conio.h>
#include "pubSysCls.h"
#include <opencv2/opencv.hpp>

using namespace sFnd;
using namespace cv;
using namespace std;

// ------------------------- GLOBALS -------------------------
Mat cameraMatrix, distCoeffs;
Mat map1, map2;
bool calibrationLoaded = false;
Rect validROI;
atomic<bool> stopFlag(false);

atomic<int> selectedRod(0); // 1–4 selected rod
atomic<int> linearStep(500);
atomic<int> rotationStep(50);
SysManager* myMgr = nullptr;
IPort* myPort = nullptr;

// --- Motor tuning values (static) ---
double motorMaxVelRPM = 4000.0;
double motorMaxAccRPMps = 10000.0;

// --------- Table Static Variables
int table_width = 6674; // Motor counts

int offenseMotorMax = 2514;
int midfieldMotorMax = 1242;
int defenseMotorMax = 3928;
int goalieMotorMax = 2021;

int offenseOffsets[3] = { 0, 2080, 4160 };
int midfieldOffsets[5] = { 0, 1358, 2716, 4074, 5432 };
int defenseOffsets[2] = { 0, 2746 };
int goalieOffsets[3] = { 0, 2327, 4653 };

int linMotorPos[4] = { 0 };


int rodXPositions[4] = { 155, 95, 35, 6 }; // offense, midfield, defense, goalie
int rotationTarget = 100;
int rotationNodeNums[4] = { 0, 1, 2, 3 }; // rotation motors

int rotBack[4] = { 1600, 200, 1600, 1600 };   // default/back position
int rotDown[4] = { 0, 0, 0, 0 };              // optional, currently unused
int rotKick[4] = { -530, -66, -530, -530 };      // “kick” position

// 2D array for relative positions: [rod][playerIndex]
int relativePos[4][5] = {}; // Max 5 players on any rod

// ------------------------- MOTOR FUNCTIONS --------------------------
bool initMotors() {
    myMgr = SysManager::Instance();
    if (!myMgr) return false;

    vector<string> comHubPorts;
    SysManager::FindComHubPorts(comHubPorts);
    if (comHubPorts.empty()) {
        cerr << "No SC Hubs found.\n";
        return false;
    }

    for (size_t i = 0; i < comHubPorts.size(); ++i)
        myMgr->ComHubPort(i, comHubPorts[i].c_str());

    myMgr->PortsOpen(comHubPorts.size());
    myPort = &myMgr->Ports(0);

    for (int i = 0; i < 8; ++i) {
        myPort->Nodes(i).EnableReq(false);
        this_thread::sleep_for(chrono::milliseconds(200));
        myPort->Nodes(i).Status.AlertsClear();
        myPort->Nodes(i).Motion.NodeStopClear();
        myPort->Nodes(i).EnableReq(true);

        double timeout = myMgr->TimeStampMsec() + 30000;
        while (!myPort->Nodes(i).Motion.IsReady()) {
            if (myMgr->TimeStampMsec() > timeout) {
                cerr << "Timeout enabling motor " << i + 1 << endl;
                return false;
            }
        }
    }

    cout << "Motors initialized successfully." << endl;
    return true;
}

double mapValueClamped(double x,
    double in_min, double in_max,
    double out_min, double out_max)
{
    double result = (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;

    if (result < out_min) return out_min;
    if (result > out_max) return out_max;

    return result;
}

// ------------------------- AUTO CONTROL --------------------------
void autoTestControl(const Point2f& ballPos) {
    if (ballPos.y >= 0) {
        int ballMotorPos = mapValueClamped(ballPos.y, 150, 0, 0, table_width);

        int* offsets[4] = { offenseOffsets, midfieldOffsets, defenseOffsets, goalieOffsets };
        int motorMax[4] = { offenseMotorMax, midfieldMotorMax, defenseMotorMax, goalieMotorMax };
        int nodeNums[4] = { 4, 5, 6, 7 };
        int playersPerRod[4] = { 3, 5, 2, 3 };

        // Loop through linear motors
        for (int rod = 0; rod < 4; ++rod) {
            int closest = 0;

            for (int i = 0; i < playersPerRod[rod]; ++i) {
                relativePos[rod][i] = offsets[rod][i] + linMotorPos[rod] - ballMotorPos;
                if (abs(relativePos[rod][i]) < abs(relativePos[rod][closest]))
                    closest = i;
            }

            linMotorPos[rod] = ballMotorPos - offsets[rod][closest];
            if (linMotorPos[rod] < 0) linMotorPos[rod] = 0;
            if (linMotorPos[rod] > motorMax[rod]) linMotorPos[rod] = motorMax[rod];

            // Only command motor if ready
            if (myPort->Nodes(nodeNums[rod]).Motion.IsReady()) {
                myPort->Nodes(nodeNums[rod]).Motion.MovePosnStart(linMotorPos[rod], true);
            }            
            cout << "Ball pixels: (" << static_cast<int>(ballPos.x) << "," << static_cast<int>(ballPos.y) << ") "
                << "Ball counts: " << static_cast<int>(ballMotorPos) << " "
                << "Closest: " << static_cast<int>(closest) << " "
                << "linMotorPos[" << rod << "]: " << static_cast<int>(linMotorPos[rod]) << " "
                << "PosnMeasured: " << static_cast<double>(myPort->Nodes(nodeNums[rod]).Motion.PosnMeasured)
                << endl;
            
        }
    }

    if (ballPos.x >= 0) {
        // Loop through rotation motors
        for (int rodIndex = 0; rodIndex < 4; ++rodIndex) {
            int targetPosition = (std::abs(ballPos.x - rodXPositions[rodIndex]) <= 10)
                ? rotKick[rodIndex]
                : rotBack[rodIndex];

                // Only command rotation motor if ready
                if (myPort->Nodes(rotationNodeNums[rodIndex]).Motion.IsReady()) {
                    myPort->Nodes(rotationNodeNums[rodIndex]).Motion.MovePosnStart(targetPosition, true);
                }
        }
    }
}

// ------------------------- USER CONTROL THREAD -------------------------
void controlThread() {
    cout << "Manual motor control active.\n";
    cout << "Type: <motor_index 0-7> <target_position>\n";
    cout << "Example: 4 1200  --> moves linear motor 4 to 1200 counts\n";
    cout << "Type 'q' to quit.\n";

    while (!stopFlag) {
        cout << "> ";
        string input;
        getline(cin, input);
        if (input.empty()) continue;

        if (input == "q") {
            stopFlag = true;
            break;
        }

        int motorIndex = -1;
        int targetPos = 0;
        istringstream iss(input);
        if (!(iss >> motorIndex >> targetPos)) {
            cout << "Invalid input. Format: <motor_index> <target_position>\n";
            continue;
        }

        if (motorIndex < 0 || motorIndex > 7) {
            cout << "Motor index must be 0–7.\n";
            continue;
        }

        auto& motor = myPort->Nodes(motorIndex);

        if (motor.Motion.IsReady()) {
            motor.Motion.MovePosnStart(targetPos, true);
            cout << "Motor " << motorIndex << " moving to " << targetPos << endl;
        }
        else {
            cout << "Motor " << motorIndex << " not ready." << endl;
        }
    }
}


// ------------------------- CAMERA FUNCTIONS -------------------------
bool initCamera(VideoCapture& cap, int index = 0) {
    cap.open(index);
    if (!cap.isOpened()) { cerr << "Failed to open camera." << endl; return false; }

    Mat frame;
    int attempts = 0;
    while (frame.empty() && attempts < 50) {
        cap >> frame; attempts++; waitKey(20);
    }

    if (frame.empty()) { cerr << "Camera did not provide a frame in time." << endl; return false; }
    return true;
}

void loadCalibration(const string& filePath) {
    FileStorage fs(filePath, FileStorage::READ);
    if (!fs.isOpened()) { cerr << "Failed to open calibration file: " << filePath << endl; calibrationLoaded = false; return; }

    int imageWidth, imageHeight;
    fs["cameraMatrix"] >> cameraMatrix;
    fs["distCoeffs"] >> distCoeffs;
    fs["imageWidth"] >> imageWidth;
    fs["imageHeight"] >> imageHeight;
    fs.release();

    Size imageSize(imageWidth, imageHeight);
    Mat newCamMatrix = getOptimalNewCameraMatrix(cameraMatrix, distCoeffs, imageSize, 1.0, imageSize, &validROI);
    initUndistortRectifyMap(cameraMatrix, distCoeffs, Mat(), newCamMatrix, imageSize, CV_16SC2, map1, map2);

    calibrationLoaded = true;
    cout << "Calibration loaded successfully.\n";
}

Rect detectFieldROI(const Mat& frame) {
    Mat hsv;
    cvtColor(frame, hsv, COLOR_BGR2HSV);
    Mat mask;
    inRange(hsv, Scalar(35, 40, 40), Scalar(85, 255, 255), mask);

    Mat kernel = getStructuringElement(MORPH_RECT, Size(5, 5));
    morphologyEx(mask, mask, MORPH_CLOSE, kernel);
    morphologyEx(mask, mask, MORPH_OPEN, kernel);

    vector<vector<Point>> contours;
    findContours(mask, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

    int largestArea = 0;
    Rect fieldROI;
    for (auto& c : contours) {
        Rect r = boundingRect(c);
        int area = r.width * r.height;
        if (area > largestArea) { largestArea = area; fieldROI = r; }
    }
    return fieldROI;
}

// ------------------------- BALL DETECTION -------------------------
Point2f guessBallPosition(const Point2f& lastBallPos) { return lastBallPos; }

Point2f detectBall(Mat& frame, Mat& maskOut, const Point2f& lastBallPos) {
    Mat hsv, mask1, mask2;
    cvtColor(frame, hsv, COLOR_BGR2HSV);

    inRange(hsv, Scalar(0, 54, 128), Scalar(14, 178, 255), mask1);
    inRange(hsv, Scalar(178, 0, 0), Scalar(180, 255, 255), mask2);
    maskOut = mask1 | mask2;

    Mat kernel = getStructuringElement(MORPH_ELLIPSE, Size(3, 3));
    morphologyEx(maskOut, maskOut, MORPH_OPEN, kernel);
    morphologyEx(maskOut, maskOut, MORPH_CLOSE, kernel);

    vector<vector<Point>> contours;
    findContours(maskOut, contours, RETR_EXTERNAL, CHAIN_APPROX_SIMPLE);

    struct Candidate { Point2f center; double score; };
    vector<Candidate> candidates;

    double expectedArea = 25.0;
    for (auto& c : contours) {
        double area = contourArea(c);
        if (area > 200) continue;

        Point2f center;
        float radius;
        minEnclosingCircle(c, center, radius);

        double perimeter = arcLength(c, true);
        double circularity = 4.0 * CV_PI * area / (perimeter * perimeter);
        if (circularity < 0.6) continue;

        double motionScore = lastBallPos.x >= 0 ? norm(center - lastBallPos) : 0;
        double sizeScore = 1.0 - abs(area - expectedArea) / expectedArea;
        double score = 0.6 * sizeScore + 0.4 * motionScore;

        candidates.push_back({ center, score });
    }

    Point2f ballPos(-1, -1);
    if (!candidates.empty()) {
        auto best = max_element(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.score < b.score; });
        ballPos = best->center;
        circle(frame, ballPos, 3, Scalar(0, 0, 255), -1);
    }
    else ballPos = guessBallPosition(lastBallPos);

    return ballPos;
}

// ------------------------- DISPLAY -------------------------
void displayFrame(Mat& frame, const Point& ballPos, const Mat& mask) {
    if (ballPos.x >= 0) {
        string posText = "Ball: x=" + to_string(ballPos.x) + " y=" + to_string(ballPos.y);
        putText(frame, posText, Point(10, 60), FONT_HERSHEY_SIMPLEX, 0.7, Scalar(255, 255, 0), 2);
        circle(frame, ballPos, 2, Scalar(0, 0, 255), -1);
    }
    else putText(frame, "Ball not found", Point(10, 60), FONT_HERSHEY_SIMPLEX, 0.7, Scalar(0, 0, 255), 2);

    imshow("Frame", frame);
    imshow("Mask", mask);
}

// ------------------------- MAIN -------------------------
int main() {
    VideoCapture cap;
    if (!initCamera(cap)) return -1;
    if (!initMotors()) return -1;
    loadCalibration("C:\\Users\\foosb\\OneDrive\\Documents\\Calibration Pics\\calibration_data.yml");

    thread ctrl(controlThread);

    Mat firstFrame;
    cap >> firstFrame;
    if (firstFrame.empty()) { cerr << "Camera did not provide a frame!" << endl; stopFlag = true; ctrl.join(); return -1; }

    Mat undistortedFull, undistorted;
    if (calibrationLoaded) {
        remap(firstFrame, undistortedFull, map1, map2, INTER_LINEAR);
        undistorted = (validROI.width > 0 && validROI.height > 0) ? undistortedFull(validROI).clone() : undistortedFull.clone();
    }
    else undistorted = firstFrame.clone();

    Rect fieldROI = detectFieldROI(undistorted);
    if (fieldROI.width == 0 || fieldROI.height == 0) { cerr << "Could not detect field!" << endl; stopFlag = true; ctrl.join(); return -1; }
    cout << "Field detected: " << fieldROI << endl;

    Point2f lastBallPos(-1, -1);
    for (int i = 4; i < 8; i++) {
        double currentPos = myPort->Nodes(i).Motion.PosnMeasured;
        cout << "Motor " << i + 1 << " current position: " << currentPos << endl;
    }

    while (!stopFlag) {
        Mat frame, mask;
        cap >> frame;
        if (frame.empty()) break;

        if (calibrationLoaded) {
            remap(frame, undistortedFull, map1, map2, INTER_LINEAR);
            undistorted = (validROI.width > 0 && validROI.height > 0) ? undistortedFull(validROI).clone() : undistortedFull.clone();
        }
        else undistorted = frame.clone();

        Mat croppedFrame = undistorted(fieldROI).clone();
        Point2f ballPos = detectBall(croppedFrame, mask, lastBallPos);
        lastBallPos = ballPos;

        autoTestControl(ballPos);
        displayFrame(croppedFrame, ballPos, mask);

        if (waitKey(1) == 27) stopFlag = true;
    }

    stopFlag = true;
    ctrl.join();
    for (int i = 0; i < 8; ++i) myPort->Nodes(i).EnableReq(false);
    myMgr->PortsClose();
    destroyAllWindows();
    cout << "Program exited cleanly." << endl;

    return 0;
}