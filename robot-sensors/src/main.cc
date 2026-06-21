#include <csignal>
#include "stereo.h"
#include "imu_by.h"

typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::CompressedImage, sensor_msgs::msg::CompressedImage> StereoCompressedImage;
typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image> StereoImage;

std::shared_ptr<Stereo> g_stereo;
ctpl::thread_pool g_pool(2);

std::shared_ptr<uint8_t> GetDmaPtr(int dmabuf, uint32_t& pitch, uint32_t* w = nullptr, uint32_t* h = nullptr)
{
    NvBufSurface *nvbuf_surf = 0;
    NvBufSurfaceFromFd(dmabuf, (void**)(&nvbuf_surf));
    NvBufSurfaceMap(nvbuf_surf, 0, 0, NVBUF_MAP_READ);
    NvBufSurfaceSyncForCpu (nvbuf_surf, 0, 0);
    pitch = nvbuf_surf->surfaceList->planeParams.pitch[0];
    if (w)
        *w = nvbuf_surf->surfaceList->planeParams.width[0];
    if (h)
        *h = nvbuf_surf->surfaceList->planeParams.height[0];
    return std::shared_ptr<uint8_t>((uint8_t*)nvbuf_surf->surfaceList->mappedAddr.addr[0],
        [nvbuf_surf](uint8_t* ptr){
            NvBufSurfaceSyncForDevice(nvbuf_surf, 0, 0);
            NvBufSurfaceUnMap(nvbuf_surf, 0, 0);
        });
}

int getrawmap(cv::Mat& map_lx, cv::Mat& map_ly, cv::Mat& map_rx, cv::Mat& map_ry)
{
    cv::Size imgsize( 1920, 1080 );
    // cv::Mat K0 = (cv::Mat_<double>(3,3) << 1157.2719727, 0, 958.8030396, 0, 1154.2510986, 537.2459717, 0, 0, 1);
    // cv::Mat D0 = (cv::Mat_<double>(1,5) << 10.3359957, 6.8555264, -0.0001381, -0.0001046, 0.4216543);
    // cv::Mat K1 = (cv::Mat_<double>(3,3) << 1154.1004639, 0, 960.4858398, 0, 1157.3264160, 541.0856323, 0, 0, 1);
    // cv::Mat D1 = (cv::Mat_<double>(1,5) << 10.4669132, 6.4361959, -0.0001530, -0.0000297, 0.3625470);
    cv::Mat K0 = (cv::Mat_<double>(3,3) << 1160.9967693206474, 0, 954.7956710535918, 0, 1163.0686279218867, 550.5349553747119, 0, 0, 1);
    cv::Mat D0 = (cv::Mat_<double>(1,5) << -0.36041706471571483, 0.15156752885897762, -0.001325720637005528, 0.0005175949640305496, -0.032744527569681874);
    cv::Mat K1 = (cv::Mat_<double>(3,3) << 1171.6453053984244, 0, 961.4953537875924, 0, 1174.5855313733077, 563.0742095431713, 0, 0, 1);
    cv::Mat D1 = (cv::Mat_<double>(1,5) << -0.3613813938020211, 0.1511372858130159, -0.0024259188366177833, 0.0005047355500739291, -0.032331385378370714);
    cv::Mat R = (cv::Mat_<double>(3,3) << 1, 0, 0, 0, 1, 0, 0, 0, 1 );
    auto newcam = cv::getOptimalNewCameraMatrix(K0, D0, imgsize, 0, cv::Size(), 0, true);
    cv::initUndistortRectifyMap(K0, D0, R, newcam, imgsize, CV_32FC1, map_lx, map_ly);
    newcam = cv::getOptimalNewCameraMatrix(K1, D1, imgsize, 0, cv::Size(), 0, true);
    cv::initUndistortRectifyMap(K1, D1, R, newcam, imgsize, CV_32FC1, map_rx, map_ry);
    return 0;
}

int getmap(cv::Mat& map_lx, cv::Mat& map_ly, cv::Mat& map_rx, cv::Mat& map_ry)
{
    cv::Mat K0 = (cv::Mat_<double>(3,3) << 1180.1180831758152, 0, 958.0136094063241, 0, 1183.033375076541, 539.5440141669006, 0, 0, 1);
    cv::Mat D0 = (cv::Mat_<double>(4,1) << -0.05304215338785798, -0.0184184945781812, -0.018573714454216454, 0.02495281950623942);
    cv::Mat K1 = (cv::Mat_<double>(3,3) << 1188.7242271640114, 0, 962.4677776284408, 0, 1192.0676446815773, 544.0133301854129, 0, 0, 1);
    cv::Mat D1 = (cv::Mat_<double>(4,1) << -0.057545143723852075, -0.004338704887042551, -0.054496156863801624, 0.0548797018272961);

    cv::Mat R = (cv::Mat_<double>(3,3) << 0.9990711637027184, 0.020387337111492324, -0.03796269673243038, -0.019802141689742137, 0.9996802050667672, 0.01572777104886607, 0.038271203824749085, -0.014961419824620287, 0.9991553787447857 );
    
    cv::Mat T = (cv::Mat_<double>(3,1) << 59.08958524245158, -1.7848865173818382, 4.475466744252819 );
    
    cv::Size imgsize( 1920, 1080 );
    
    cv::Mat R1;
    cv::Mat R2;
    cv::Mat P1;
    cv::Mat P2;
    cv::Mat Q;
    
    cv::fisheye::stereoRectify( K0, D0, K1, D1, imgsize, R, T, R1, R2, P1, P2, Q, 0, cv::Size(0,0), 0, 0);
    cv::fisheye::initUndistortRectifyMap(K0, D0, R1, P1, imgsize, CV_32FC1, map_lx, map_ly);
    cv::fisheye::initUndistortRectifyMap(K1, D1, R2, P2, imgsize, CV_32FC1, map_rx, map_ry);
    return 0;
}

int getpmap(cv::Mat& map_lx, cv::Mat& map_ly, cv::Mat& map_rx, cv::Mat& map_ry)
{
    // cv::Mat K0 = (cv::Mat_<double>(3,3) << 446.27386231, 0, 961.87381244, 0, 446.37601849, 717.90130794, 0, 0, 1);
    // cv::Mat D0 = (cv::Mat_<double>(4,1) << 0.2194753, -0.05461437, 0.00538428, -0.00032795);
    // cv::Mat K1 = (cv::Mat_<double>(3,3) << 446.27386231, 0, 961.87381244, 0, 446.37601849, 717.90130794, 0, 0, 1);
    // cv::Mat D1 = (cv::Mat_<double>(4,1) << 0.2194753, -0.05461437, 0.00538428, -0.00032795);
    cv::Mat K0 = (cv::Mat_<double>(3,3) << 441.2754822, 0, 958.5650635, 0, 441.3921204, 718.6662598, 0, 0, 1);
    cv::Mat D0 = (cv::Mat_<double>(4,1) << 0.2181196, -0.0565334, 0.0075182, -0.0008265);
    cv::Mat K1 = (cv::Mat_<double>(3,3) << 443.9125671, 0, 960.2565918, 0, 443.9443665, 719.5092163, 0, 0, 1);
    cv::Mat D1 = (cv::Mat_<double>(4,1) << 0.2177977, -0.0550682, 0.0068536, -0.0007295);
    cv::Size imgsize( 1920, 1440 );
    double degree = 42;
    double sinvalue = std::sin(degree*M_PI/180);
    double cosvalue = std::cos(degree*M_PI/180);
    cv::Mat R0 = (cv::Mat_<double>(3,3) << cosvalue, 0, -sinvalue, 0, 1, 0, sinvalue, 0, cosvalue);
    cv::Mat R1 = (cv::Mat_<double>(3,3) << cosvalue, 0, sinvalue, 0, 1, 0, -sinvalue, 0, cosvalue);
    cv::Mat KN;
    K0.copyTo(KN);
    KN.at<double>(0,0) *= 2;
    KN.at<double>(1,1) *= 2;
    cv::fisheye::initUndistortRectifyMap(K0, D0, R0, KN, imgsize, CV_32FC1, map_lx, map_ly);
    K1.copyTo(KN);
    KN.at<double>(0,0) *= 2;
    KN.at<double>(1,1) *= 2;
    cv::fisheye::initUndistortRectifyMap(K1, D1, R1, KN, imgsize, CV_32FC1, map_rx, map_ry);
    return 0;
}

void getfrontmap(std::shared_ptr<NvRemap>& left, std::shared_ptr<NvRemap>& right, bool online = false)
{
    cv::Mat K0 = (cv::Mat_<double>(3,3) <<
                                        1155.0941015820981, 0, 955.8317495701178,
                                        0, 1154.7627203657878, 766.9846105894875,
                                        0, 0, 1);
    cv::Mat D0 = (cv::Mat_<double>(1,5) << 
                                        -0.36428006187211276,
                                        0.1757676908084214,
                                        -0.0002541727926835023,
                                        -0.00014115569171839918,
                                        -0.051158142134815246);
    cv::Mat K1 = (cv::Mat_<double>(3,3) <<
                                        1152.4972448924443, 0, 957.3510072780055,
                                        0, 1153.3019958870107, 764.847549444659,
                                        0, 0, 1);
    cv::Mat D1 = (cv::Mat_<double>(1,5) <<
                                        -0.369468943624205,
                                        0.18465822498145718,
                                        -0.0002485921502964931,
                                        0.0004729707664192531,
                                        -0.055584827223848686);

    cv::Mat R = (cv::Mat_<double>(3,3) <<
                                        0.9995721458835757, -0.029053652408161858, 0.0033779365668223952,
                                        0.0290475705484817, 0.9995763444855031, 0.0018358077867329135,
                                        -0.00342984240669217, -0.0017369014780813355, 0.9999926096498517);
    cv::Mat T = (cv::Mat_<double>(3,1) << -60.020375815900834, -1.711337158644911, -0.340879631638236);
    int bei = 3;
    cv::Size imgsize( 1920 / bei, 1536 / bei);
    // K0 /= bei;
    // K1 /= bei;
    cv::Mat R0, R1, P0, P1, Q;    
    cv::stereoRectify( K0, D0, K1, D1, imgsize, R, T, R0, R1, P0, P1, Q, 0, 0, cv::Size(0.0,0.0), 0, 0);
    std::cout << P0 << std::endl;
    std::cout << P1 << std::endl;
    left = std::make_shared<NvRemap>(imgsize.width, imgsize.height, bei, K0, D0, R0, P0, online);
    right = std::make_shared<NvRemap>(imgsize.width, imgsize.height, bei, K1, D1, R1, P1, online);
}

void gett2map(std::shared_ptr<NvRemap>& left, std::shared_ptr<NvRemap>& right, cv::Mat& Q, bool online = false)
{
    cv::Mat K0 = (cv::Mat_<double>(3,3) <<
                                        1066.2716361072653, 0, 964.4105384438868,
                                        0, 1069.7371618473646, 780.4712326095465,
                                        0, 0, 1);
    cv::Mat D0 = (cv::Mat_<double>(1,5) << 
                                        -0.2796033888637634,
                                        0.06590915635808765,
                                        -0.003462356669024931,
                                        -0.0002803808813077238,
                                        0.0);
    cv::Mat K1 = (cv::Mat_<double>(3,3) <<
                                        1070.9329518128689, 0, 951.7177683330093,
                                        0, 1074.3471748928484, 782.1657729499152,
                                        0, 0, 1);
    cv::Mat D1 = (cv::Mat_<double>(1,5) <<
                                        -0.27722985987192783,
                                        0.06363490350085271,
                                        -0.0035959205579428524,
                                        0.0003617552084137271,
                                        0.0);

    cv::Mat R = (cv::Mat_<double>(3,3) <<
                                        0.999895246603321, 0.013177773887828887, 0.005986826825849969,
                                        -0.01317982404504816, 0.9999130964023432, 0.0003031191473662799,
                                        -0.005982312113475196, -0.000381992718758872, 0.9999820328502594);
    cv::Mat T = (cv::Mat_<double>(3,1) << -0.05945628577959692, 0.0015461561743913008, 0.0015115074201129876);
    int bei = 2;
    cv::Size imgsize(1920, 1536);

    cv::Mat R0, R1, P0, P1;
    cv::stereoRectify(K0, D0, K1, D1, imgsize, R, T, R0, R1, P0, P1, Q, 0, 0, cv::Size(0.0,0.0), 0, 0);

    std::cout << P0 << std::endl;
    std::cout << P1 << std::endl;
    Q = (cv::Mat_<double>(1,4) << P0.at<double>(0,0) / bei, T.at<double>(0,0) / -1000.0, P0.at<double>(0,2) / bei, P0.at<double>(1,2) / bei);
    std::cout << Q << std::endl;
    left = std::make_shared<NvRemap>(imgsize.width / bei, imgsize.height / bei, bei, K0, D0, R0, P0, online);
    right = std::make_shared<NvRemap>(imgsize.width / bei, imgsize.height / bei, bei, K1, D1, R1, P1, online);
}

void gett1map(std::shared_ptr<NvRemap>& left, 
              std::shared_ptr<NvRemap>& right, 
              std::array<sensor_msgs::msg::CameraInfo, 2>& infos, 
              bool online = false)
{
    cv::Mat K0 = (cv::Mat_<double>(3,3) <<
                                        1142.9162303441672, 0, 932.1294319164416,
                                        0, 1142.3467673788414, 770.682767957507,
                                        0, 0, 1);
    cv::Mat D0 = (cv::Mat_<double>(1,5) << 
                                        -0.3699413828559538,
                                        0.18945007969387223,
                                        -0.0025587098610218087,
                                        0.0019543317209025145,
                                        -0.05821278451213701);
    cv::Mat K1 = (cv::Mat_<double>(3,3) <<
                                        1112.1024484530583, 0, 931.5629817145999,
                                        0, 1112.6769868325516, 775.062294860804,
                                        0, 0, 1);
    cv::Mat D1 = (cv::Mat_<double>(1,5) <<
                                        -0.346715770126674,
                                        0.1597858072215017,
                                        -0.003641834668078781,
                                        0.002173319287066218,
                                        -0.04137722901781586);

    cv::Mat R = (cv::Mat_<double>(3,3) <<
                                        0.9995766031572711, -0.02588405194433147, 0.01329023233485263,
                                        0.025973225475711775, 0.9996409732818317, -0.006581496375461548,
                                        -0.01311510499229987, 0.006923899991733484, 0.9998900207672569);
    cv::Mat T = (cv::Mat_<double>(3,1) << -59.78509635570907, -1.2151592631300905, -10.791138855918122);
    int bei = 3;
    cv::Size imgsize(1920, 1536);

    cv::Mat R0, R1, P0, P1, Q;
    cv::stereoRectify(K0, D0, K1, D1, imgsize, R, T, R0, R1, P0, P1, Q, 0, 0);

    std::cout << P0 << std::endl;
    std::cout << P1 << std::endl;
    infos[0].d = {0, 0, 0, 0, 0};
    infos[1].d = {0, 0, 0, 0, 0};
    infos[0].k[0] = P0.at<double>(0,0) / bei;
    infos[1].k[0] = P1.at<double>(0,0) / bei;
    infos[0].k[2] = P0.at<double>(0,2) / bei;
    infos[1].k[2] = P1.at<double>(0,2) / bei;
    infos[0].k[4] = P0.at<double>(1,1) / bei;
    infos[1].k[4] = P1.at<double>(1,1) / bei;
    infos[0].k[5] = P0.at<double>(1,2) / bei;
    infos[1].k[5] = P1.at<double>(1,2) / bei;
    infos[0].k[8] = infos[1].k[8] = 1;
    for(int i = 0; i < 12; i++) {
        infos[0].p[i] = P0.at<double>(i/4, i%4) / bei;
        infos[1].p[i] = P1.at<double>(i/4, i%4) / bei;
    }
    infos[0].p[10] = infos[1].p[10] = 1;
    infos[0].r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    infos[1].r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    infos[0].p[3] = 0;
    infos[1].p[3] = T.at<double>(0,0);
    infos[0].distortion_model = "plumb_bob";
    infos[1].distortion_model = "plumb_bob";
    infos[0].width = imgsize.width / bei;
    infos[0].height = imgsize.height / bei;
    infos[1].width = imgsize.width / bei;
    infos[1].height = imgsize.height / bei;
    left = std::make_shared<NvRemap>(imgsize.width / bei, imgsize.height / bei, bei, K0, D0, R0, P0, online);
    right = std::make_shared<NvRemap>(imgsize.width / bei, imgsize.height / bei, bei, K1, D1, R1, P1, online);
}

void decodeCallback(
    const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr& pub,
    const sensor_msgs::msg::CompressedImage::SharedPtr& img)
{
    struct {
        int fd;
        std::shared_ptr<uint8_t> devptr;
        uint32_t width, height, pixfmt, pitch;
    } nvimage;
    std::shared_ptr<NvJPEGDecoder> jpegd(NvJPEGDecoder::createJPEGDecoder("jpegdec"));
    jpegd->decodeToFd(nvimage.fd, (uint8_t*)img->data.data(), img->data.size(), nvimage.pixfmt, nvimage.width, nvimage.height);
    static std::shared_ptr<NvResize> nvresize(new NvResize(nvimage.width / 3, nvimage.height / 3, 3));
    nvimage.devptr = GetDmaPtr(nvresize->Resize(nvimage.fd), nvimage.pitch, &nvimage.width, &nvimage.height);
    auto cv_image = cv_bridge::CvImage(img->header, "mono8",
        cv::Mat(nvimage.height, nvimage.width, CV_8UC1, nvimage.devptr.get(), nvimage.pitch));
    pub->publish(*cv_image.toImageMsg());
}

void callback(rclcpp::Publisher<sensor_msgs::msg::Image>& depth_pub, rclcpp::Publisher<sensor_msgs::msg::Image>& left_pub, rclcpp::Publisher<sensor_msgs::msg::Image>& right_pub,
    std::shared_ptr<NvRemap> lremp, std::shared_ptr<NvRemap> rremap,
    const sensor_msgs::msg::CompressedImage::ConstPtr& left, const sensor_msgs::msg::CompressedImage::ConstPtr& right)
{
    struct {
        int fd;
        std::shared_ptr<uint8_t> devptr;
        uint32_t width, height, pixfmt;
    } leftimage, rightimage;
    cv::Mat disparity, leftmat, rightmat;
    std::mutex mtx;
    std::condition_variable cv;
    std::atomic<int> count(2);

    g_pool.push(std::bind([&leftimage, &left, &lremp, &leftmat, &count, &cv]{
        uint32_t pitch;
        std::shared_ptr<NvJPEGDecoder> jpegd(NvJPEGDecoder::createJPEGDecoder("jpegdec"));
        jpegd->decodeToFd(leftimage.fd, (uint8_t*)left->data.data(), left->data.size(), leftimage.pixfmt, leftimage.width, leftimage.height);
        leftimage.fd = lremp->Remap(leftimage.fd);
        leftimage.devptr = GetDmaPtr(leftimage.fd, pitch, &leftimage.width, &leftimage.height);
        leftmat = cv::Mat(leftimage.height, leftimage.width, CV_8UC1, leftimage.devptr.get(), pitch);
        count--;
        cv.notify_one();
    }));
    g_pool.push(std::bind([&rightimage, &right, &rremap, &rightmat, &count, &cv]{
        uint32_t pitch;
        std::shared_ptr<NvJPEGDecoder> jpegd(NvJPEGDecoder::createJPEGDecoder("jpegdec"));
        jpegd->decodeToFd(rightimage.fd, (uint8_t*)right->data.data(), right->data.size(), rightimage.pixfmt, rightimage.width, rightimage.height);
        rightimage.fd = rremap->Remap(rightimage.fd);
        rightimage.devptr = GetDmaPtr(rightimage.fd, pitch, &rightimage.width, &rightimage.height);
        rightmat = cv::Mat(rightimage.height, rightimage.width, CV_8UC1, rightimage.devptr.get(), pitch);
        count--;
        cv.notify_one();
    }));
    {
        std::unique_lock<std::mutex> lock(mtx);
        cv.wait(lock, [&count]{ return count.load() == 0; });
    }
    if (g_stereo == nullptr)
        g_stereo = std::make_shared<Stereo>(leftimage.width, leftimage.height);
    g_stereo->GetDisparity(leftimage.fd, rightimage.fd, disparity);
    auto cv_image_left = cv_bridge::CvImage(left->header, "mono8", leftmat);
    left_pub.publish(*cv_image_left.toImageMsg());
    auto cv_image_right = cv_bridge::CvImage(right->header, "mono8", rightmat);
    right_pub.publish(*cv_image_right.toImageMsg());
    auto cv_image_depth = cv_bridge::CvImage(left->header, "16UC1", disparity);
    depth_pub.publish(*cv_image_depth.toImageMsg());
    return ;
}

class RosPub : public Video
{
public:
    RosPub(rclcpp::Node::SharedPtr node, std::vector<int> dev) : Video(dev), m_node(node)
    {
        gett1map(m_remp[0], m_remp[1], m_front_camera_info, true);
        m_stereo = std::make_shared<Stereo>(640, 512);
        m_depth_pub = node->create_publisher<sensor_msgs::msg::Image>("/front_depth/image_raw", 10);
        m_front_pub[0] = node->create_publisher<sensor_msgs::msg::Image>("/left/image_rect", 10);
        m_front_pub[1] = node->create_publisher<sensor_msgs::msg::Image>("/right/image_rect", 10);
        m_front_caminfo_pub[0] = node->create_publisher<sensor_msgs::msg::CameraInfo>("/left/camera_info_rect", 10);
        m_front_caminfo_pub[1] = node->create_publisher<sensor_msgs::msg::CameraInfo>("/right/camera_info_rect", 10);
        for (auto& d : dev)
        {
            m_jpgpub[d] = node->create_publisher<sensor_msgs::msg::CompressedImage>("/" + m_name[d] + "/image_raw/compressed", 10);
            m_rawpub[d] = node->create_publisher<sensor_msgs::msg::Image>("/" + m_name[d] + "/image_raw", 10);
        }
        m_cloud_pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("/front_depth/points", 10);
        m_init = true;
        m_depth = true;
    }

    void PubDepthPointCloud(cv::Mat& disparity, rclcpp::Time stamp)
    {
        pcl::PointCloud<pcl::PointXYZ> cloud;
        cloud.width = disparity.cols;
        cloud.height = disparity.rows;
        cloud.is_dense = false;
        cloud.points.resize(cloud.width * cloud.height);
        double dp = m_Q.at<double>(0,0) * m_Q.at<double>(0,1);
        double fx = m_Q.at<double>(0,0);
        double fy = m_Q.at<double>(0,0);
        double cx = m_Q.at<double>(0,2);
        double cy = m_Q.at<double>(0,3);
        double min_depth = 100;
        double max_depth = 0.1;
        int filter_count = 20;
        // 填充点云数据
        for (int i = filter_count; i < disparity.rows - filter_count; i++) {
            for (int j = filter_count; j < disparity.cols - filter_count; j++) {
                uint16_t d = disparity.at<uint16_t>(i, j);
                if (d == 0 || d > 127)
                    continue;
                double depth = dp / d;
                min_depth = std::min(min_depth, depth);
                max_depth = std::max(max_depth, depth);
                if (depth > 5.0 || depth < 0.1)
                    continue;
                uint32_t idx = i * disparity.cols + j;
                cloud.points[idx].x = (j - cx) * depth / fx;
                cloud.points[idx].y = (i - cy) * depth / fy;
                cloud.points[idx].z = depth;
            }
        }
        std::cout << "min_depth: " << min_depth << ", max_depth: " << max_depth << std::endl;
        // 转换为 ROS 消息
        sensor_msgs::msg::PointCloud2 cloud_msg;
        pcl::toROSMsg(cloud, cloud_msg);

        // 设置消息头
        cloud_msg.header.frame_id = "world";
        cloud_msg.header.stamp = stamp;

        std::cout << "publish point cloud" << std::endl;
        // 发布消息
        m_cloud_pub->publish(cloud_msg);
    }

#if 1
    void GetRaw(int dev, int fd, uint64_t us)
    {
        if (dev > 1 || !m_init)
            return ;
        uint32_t pitch, width, height;
        auto header = std_msgs::msg::Header();
        struct timespec tp;
        clock_gettime(CLOCK_MONOTONIC, &tp);
        long long nowtsus = tp.tv_sec * 1000000 + tp.tv_nsec / 1000 - us;
        header.stamp = m_node->now() - rclcpp::Duration::from_seconds(nowtsus / 1e6);
        // header.stamp.nanosec = (header.stamp.nanosec / 100000000) * 100000000;
        // header.stamp.nanosec += 50000000;
        header.frame_id = (dev == 0) ? "front_1" : "front_2";
        m_remp[dev]->SetInput(fd);
        m_frontfd[dev] = m_remp[dev]->Remap();
        auto ptr = GetDmaPtr(m_frontfd[dev], pitch, &width, &height);
        cv::Mat image(height, width, CV_8UC3, ptr.get(), pitch);
        m_front_camera_info[dev].header.stamp = header.stamp;
        m_front_caminfo_pub[dev]->publish(m_front_camera_info[dev]);
        m_front_pub[dev]->publish(*cv_bridge::CvImage(header, "rgb8", image).toImageMsg());
    }
#else
    void GetRaw(int dev, int fd, uint64_t us)
    {
        if (!m_init || !m_depth)
            return;
        if (dev > 1 || m_frontth.n_idle() == 0)
            return ;
        m_frontpts[dev] = us;
        m_remp[dev]->SetInput(fd);
        if (abs(m_frontpts[0] - m_frontpts[1]) < 5000)
        {
            m_frontth.push(std::bind([this, us]{
                cv::Mat disparity, leftmat, rightmat;
                uint32_t pitch, width, height;
                m_frontfd[0] = m_remp[0]->Remap();
                m_frontfd[1] = m_remp[1]->Remap();
                // m_stereo->GetDisparity(m_frontfd[0], m_frontfd[1], disparity);
                auto header = std_msgs::msg::Header();
                struct timespec tp;
                clock_gettime(CLOCK_MONOTONIC, &tp);
                long long nowtsus = tp.tv_sec * 1000000 + tp.tv_nsec / 1000 - us;
                header.stamp = m_node->now() - rclcpp::Duration::from_seconds(nowtsus / 1e6);
                header.frame_id = "depth";
                header.stamp.nanosec = (header.stamp.nanosec / 100000000) * 100000000;
                header.stamp.nanosec += 50000000;
                auto ptr = GetDmaPtr(m_frontfd[0], pitch, &width, &height);
                leftmat = cv::Mat(height, width, CV_8UC1, ptr.get(), pitch);
                auto rptr = GetDmaPtr(m_frontfd[1], pitch, &width, &height);
                rightmat = cv::Mat(height, width, CV_8UC1, rptr.get(), pitch);
                m_front_camera_info[0].header.stamp = header.stamp;
                m_front_camera_info[1].header.stamp = header.stamp;
                m_front_caminfo_pub[0]->publish(m_front_camera_info[0]);
                m_front_caminfo_pub[1]->publish(m_front_camera_info[1]);
                auto cv_image_left = cv_bridge::CvImage(header, "bgr8", leftmat);
                auto cv_image_right = cv_bridge::CvImage(header, "bgr8", rightmat);
                m_front_pub[0]->publish(*cv_image_left.toImageMsg());
                m_front_pub[1]->publish(*cv_image_right.toImageMsg());
                // auto cv_image_depth = cv_bridge::CvImage(header, "16UC1", disparity);
                // m_depth_pub.publish(*cv_image_depth.toImageMsg());
            }));
        }
        else
            std::cout << "delay:" << abs(m_frontpts[0] - m_frontpts[1]) << std::endl;
    }
#endif
    void GetJpg(int dev, std::vector<uint8_t>& jpg, uint64_t us)
    {
        if (!m_init)
            return;
        if (m_jpgpub.count(dev) == 0)
            return;
        sensor_msgs::msg::CompressedImage msg;
        msg.format = "jpeg";
        msg.data.assign(jpg.begin(), jpg.end());
        struct timespec tp;
        clock_gettime(CLOCK_MONOTONIC, &tp);
        long long nowtsus = tp.tv_sec * 1000000 + tp.tv_nsec / 1000 - us;
        if (nowtsus > 120000)
            std::cout << "dev:" << dev << ", delay us:" << nowtsus << ", " << us << "." << std::endl;
        msg.header.stamp = m_node->now() - rclcpp::Duration::from_seconds(nowtsus / 1e6);
        msg.header.frame_id = m_name[dev];
        if (m_jpgts.count(dev) == 0 || tp.tv_sec != m_jpgts[dev])
        {
            m_jpgpub[dev]->publish(msg);
            m_jpgts[dev] = tp.tv_sec;
        }
    }

    void GetGray(int dev, int fd, uint64_t us)
    {
        if (!m_init || dev > 1)
            return;
        if (m_rawpub.count(dev) == 0)
            return;
        uint32_t pitch, width, height;
        auto ptr = GetDmaPtr(fd, pitch, &width, &height);
        cv::Mat image(height, width, CV_8UC1, (uint8_t*)ptr.get(), pitch);
        auto header = std_msgs::msg::Header();
        struct timespec tp;
        clock_gettime(CLOCK_MONOTONIC, &tp);
        long long nowtsus = tp.tv_sec * 1000000 + tp.tv_nsec / 1000 - us;
        header.stamp = m_node->now() - rclcpp::Duration::from_seconds(nowtsus / 1e6);
        header.frame_id = m_name[dev];
        auto cv_image = cv_bridge::CvImage(header, "mono8", image);
        m_rawpub[dev]->publish(*cv_image.toImageMsg());
    }

private:
    rclcpp::Node::SharedPtr m_node;
    std::map<int, std::string> m_name = {
        {0, "front_1"},
        {1, "front_2"},
        {2, "camera_2"},
        {3, "camera_4"},
        {6, "camera_1"},
        {7, "camera_3"}
    };
    std::map<int, rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr> m_jpgpub;
    std::map<int, uint64_t> m_jpgts;
    std::map<int, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> m_rawpub;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr m_depth_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_cloud_pub;
    std::array<rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr, 2> m_front_pub;
    std::array<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr, 2> m_front_caminfo_pub;
    std::array<sensor_msgs::msg::CameraInfo, 2> m_front_camera_info;
    std::shared_ptr<NvRemap> m_remp[2];
    int64_t m_frontpts[2];
    int m_frontfd[2];
    ctpl::thread_pool m_frontth{1};
    std::shared_ptr<Stereo> m_stereo;
    bool m_init = false, m_depth = false;
    cv::Mat m_Q;
};

std::shared_ptr<RosPub> g_rospub;

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<IMUNode>("camera_imu");

    int mode = atoi(argv[1]);
    RCLCPP_INFO(node->get_logger(), "mode:%d.", mode);

    auto left_pub = node->create_publisher<sensor_msgs::msg::Image>("/front_1/image_raw", 10);
    auto right_pub = node->create_publisher<sensor_msgs::msg::Image>("/front_2/image_raw", 10);

    if (mode == 0)
    {
        // auto sub_front1 = node->create_subscription<sensor_msgs::msg::CompressedImage>(
        //     "/front_1/image_raw/compressed", 10,
        //     [left_pub](const sensor_msgs::msg::CompressedImage::SharedPtr& msg) {
        //         decodeCallback(left_pub, msg);
        //     });
        // auto sub_front2 = node->create_subscription<sensor_msgs::msg::CompressedImage>(
        //     "/front_2/image_raw/compressed", 10,
        //     [right_pub](const sensor_msgs::msg::CompressedImage::SharedPtr& msg) {
        //         decodeCallback(right_pub, msg);
        //     });
        // rclcpp::spin(node);
        // rclcpp::shutdown();
    }
    else if (mode == 1)
    {
        // std::shared_ptr<NvRemap> lremp, rremap;
        // getfrontmap(lremp, rremap);
        // auto depth_pub = node->create_publisher<sensor_msgs::msg::Image>("/front_depth/image_raw", 10);
        // auto leftcimage = node->create_subscription<sensor_msgs::msg::CompressedImage>("/front_1/image_raw/compressed", 10, std::bind(decodeCallback, left_pub, std::placeholders::_1));
        // auto rightcimage = node->create_subscription<sensor_msgs::msg::CompressedImage>("/front_2/image_raw/compressed", 10, std::bind(decodeCallback, right_pub, std::placeholders::_1));
        // rclcpp::spin(node);
        // rclcpp::shutdown();
    }
    else if (mode == 2)
    {
        std::vector<int> dev = {0,1,2,3,6,7};
        // std::vector<int> dev = {0,1};
        g_rospub = std::make_shared<RosPub>(node, dev);
        rclcpp::spin(node);
        rclcpp::shutdown();
    }
    else if (mode == 3)
    {
        // auto c1_pub = node->create_publisher<sensor_msgs::msg::Image>("/camera_1/image_raw", 10);
        // auto c2_pub = node->create_publisher<sensor_msgs::msg::Image>("/camera_2/image_raw", 10);
        // auto sub_c1 = node->create_subscription<sensor_msgs::msg::CompressedImage>("/camera_1/image_raw/compressed", 10, std::bind(decodeCallback, c1_pub, std::placeholders::_1));
        // auto sub_c2 = node->create_subscription<sensor_msgs::msg::CompressedImage>("/camera_2/image_raw/compressed", 10, std::bind(decodeCallback, c2_pub, std::placeholders::_1));
        // rclcpp::spin(node);
        // rclcpp::shutdown();
    }
    return 0;
}
