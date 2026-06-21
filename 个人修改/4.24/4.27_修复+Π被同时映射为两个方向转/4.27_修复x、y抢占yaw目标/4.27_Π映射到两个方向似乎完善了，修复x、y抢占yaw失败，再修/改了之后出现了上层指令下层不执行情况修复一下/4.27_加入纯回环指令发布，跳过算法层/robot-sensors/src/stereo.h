#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/qos.hpp>
#include <cv_bridge/cv_bridge.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <sensor_msgs/msg/point_cloud2.h>
#include <sensor_msgs/msg/camera_info.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <opencv2/core/version.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/calib3d/calib3d.hpp>
#include <vpi/OpenCVInterop.hpp>

#include <NvJpegDecoder.h>
#include <vpi/Image.h>
#include <vpi/Status.h>
#include <vpi/Stream.h>
#include <vpi/algo/ConvertImageFormat.h>
#include <vpi/algo/Rescale.h>
#include <vpi/algo/StereoDisparity.h>
#include <cuda.h>
#include <cuda_runtime.h>
#include <cuda_runtime_api.h>

#include <cstring>
#include <cmath>
#include <iostream>
#include <sstream>
#include <memory>
#include <vector>
#include <thread>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <errno.h>
#include "ctpl_stl.h"

#include "NvJpgenc.h"
#include "video.h"
#include "NvRemap.h"
#include "NvResize.h"

#define CHECK_STATUS(STMT)                                    \
    do                                                        \
    {                                                         \
        VPIStatus status = (STMT);                            \
        if (status != VPI_SUCCESS)                            \
        {                                                     \
            char buffer[VPI_MAX_STATUS_MESSAGE_LENGTH];       \
            vpiGetLastStatusMessage(buffer, sizeof(buffer));  \
            std::ostringstream ss;                            \
            ss << vpiStatusGetName(status) << ": " << buffer; \
            throw std::runtime_error(ss.str());               \
        }                                                     \
    } while (0);

enum class MaxDisparity : int {
    Max128 = 128,
    Max256 = 256
};

class Stereo
{
public:
    Stereo(uint32_t w, uint32_t h, MaxDisparity maxDisparity = MaxDisparity::Max128);
    ~Stereo();

    bool GetDisparity(cv::Mat& left, cv::Mat& right, cv::Mat& disparity);
    bool GetDisparity(int left, int right, cv::Mat& disparity);

private:
    bool Process(cv::Mat& disparity);
    VPIImage m_stereoLeft    = NULL;
    VPIImage m_stereoRight   = NULL;
    VPIImage m_disparity     = NULL;
    VPIImage m_tdisparity     = NULL;
    void *m_tcudaptr;
    VPIImage leftimg = NULL, rightimg = NULL, tmpLeft = NULL, tmpRight = NULL;
    VPIImage ttleft, ttright;
    VPIStream m_stream       = NULL;
    VPIPayload m_stereo      = NULL;
    MaxDisparity m_maxDisparity;
    uint32_t m_width, m_height;
    cudaStream_t m_streamWaiter = nullptr;
};
