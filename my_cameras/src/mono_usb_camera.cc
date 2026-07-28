/**
 * usb_camera live monocular SLAM for ORB-SLAM3
 *
 * Captures frames from a webcam (e.g. usb_camera virtual camera)
 * via OpenCV VideoCapture and feeds them to ORB-SLAM3 in real time.
 *
 * Usage: ./mono_usb_camera PATH_TO_VOCABULARY PATH_TO_SETTINGS
 */

#include <iostream>
#include <chrono>

#include <opencv2/core/core.hpp>
#include <opencv2/videoio.hpp>
#include <opencv2/imgproc.hpp>

#include <System.h>

using namespace std;

int main(int argc, char **argv)
{
    if (argc != 3)
    {
        cerr << endl
             << "Usage: ./mono_usb_camera path_to_vocabulary path_to_settings" << endl;
        return 1;
    }

    // Open webcam (usb_camera usually shows up as /dev/video0 or /dev/video1)
    cv::VideoCapture cap(4);
    if (!cap.isOpened())
    {
        cap.open(1);  // try camera 1
        if (!cap.isOpened())
        {
            cerr << "ERROR: Could not open camera 0 or 1." << endl;
            cerr << "Is usb_camera running? Check with: ls /dev/video*" << endl;
            return -1;
        }
    }

    cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);

    cout << "Camera opened: " << cap.get(cv::CAP_PROP_FRAME_WIDTH) << "x"
         << cap.get(cv::CAP_PROP_FRAME_HEIGHT) << " @ "
         << cap.get(cv::CAP_PROP_FPS) << " fps" << endl;

    // Create SLAM system (monocular, with viewer)
    ORB_SLAM3::System SLAM(argv[1], argv[2], ORB_SLAM3::System::MONOCULAR, true);

    float imageScale = SLAM.GetImageScale();

    cout << "SLAM running. Close the viewer window or press Ctrl+C to exit." << endl;

    cv::Mat frame, im;
    double t_start = chrono::duration_cast<chrono::milliseconds>(
                         chrono::system_clock::now().time_since_epoch()).count() / 1000.0;

    while (!SLAM.isShutDown())
    {
        cap >> frame;
        if (frame.empty())
        {
            cerr << "Blank frame — camera disconnected?" << endl;
            break;
        }

        double timestamp = chrono::duration_cast<chrono::milliseconds>(
                               chrono::system_clock::now().time_since_epoch()).count() / 1000.0 - t_start;

        // Convert to grayscale
        if (frame.channels() == 3)
            cv::cvtColor(frame, im, cv::COLOR_BGR2GRAY);
        else
            im = frame;

        // Resize if needed
        if (imageScale != 1.f)
        {
            int w = im.cols * imageScale;
            int h = im.rows * imageScale;
            cv::resize(im, im, cv::Size(w, h));
        }

        SLAM.TrackMonocular(im, timestamp);
    }

    SLAM.Shutdown();
    SLAM.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
    SLAM.SaveTrajectoryTUM("CameraTrajectory.txt");

    cout << "Trajectory saved to CameraTrajectory.txt" << endl;
    return 0;
}
