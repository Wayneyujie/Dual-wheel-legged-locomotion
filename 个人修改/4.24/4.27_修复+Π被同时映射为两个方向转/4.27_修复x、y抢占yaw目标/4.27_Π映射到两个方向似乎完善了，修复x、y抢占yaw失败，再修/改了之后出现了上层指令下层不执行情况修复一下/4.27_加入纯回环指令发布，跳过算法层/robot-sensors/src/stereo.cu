#include "stereo.h"

#define THREADS_PER_BLOCK 16
#define DIVUP(m, n) ((m) / (n) + ((m) % (n) > 0))

__global__ void DisparityProcess(void *dst, uint32_t dstpitch, void *src, uint32_t srcpitch, uint32_t width, uint32_t height, float scaler)
{
    uint32_t x = blockIdx.x * blockDim.x + threadIdx.x;
    uint32_t y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height)
        return;
    ((int16_t*)dst)[x + y * dstpitch] = (int16_t)(((int16_t*)src)[x + y * srcpitch] * scaler);
}

Stereo::Stereo(uint32_t w, uint32_t h, MaxDisparity maxDisparity) : m_width(w), m_height(h), m_maxDisparity(maxDisparity)
{
    // Create the stream that will be used for processing.
    CHECK_STATUS(vpiStreamCreate(0, &m_stream));
    VPIStereoDisparityEstimatorCreationParams stereoParams;
    CHECK_STATUS(vpiInitStereoDisparityEstimatorCreationParams(&stereoParams));
    stereoParams.maxDisparity = (int)maxDisparity;
    CHECK_STATUS(vpiCreateStereoDisparityEstimator(VPI_BACKEND_OFA, w, h,
        VPI_IMAGE_FORMAT_Y16_ER_BL, &stereoParams, &m_stereo));
    // Create the image where the disparity map will be stored.
    CHECK_STATUS(vpiImageCreate(w, h, VPI_IMAGE_FORMAT_S16_BL, 0, &m_disparity));
    CHECK_STATUS(vpiImageCreate(w, h, VPI_IMAGE_FORMAT_Y16_ER_BL, 0, &m_stereoLeft));
    CHECK_STATUS(vpiImageCreate(w, h, VPI_IMAGE_FORMAT_Y16_ER_BL, 0, &m_stereoRight));
    CHECK_STATUS(vpiImageCreate(w, h, VPI_IMAGE_FORMAT_Y16_ER, 0, &tmpLeft));
    CHECK_STATUS(vpiImageCreate(w, h, VPI_IMAGE_FORMAT_Y16_ER, 0, &tmpRight));
    CHECK_STATUS(vpiImageCreate(w, h, VPI_IMAGE_FORMAT_U8, 0, &ttleft));
    CHECK_STATUS(vpiImageCreate(w, h, VPI_IMAGE_FORMAT_U8, 0, &ttright));
    cudaStreamCreateWithFlags(&m_streamWaiter, cudaStreamNonBlocking);

    VPIImageData data;
    data.bufferType = VPI_IMAGE_BUFFER_CUDA_PITCH_LINEAR;
    data.buffer.pitch.format = VPI_IMAGE_FORMAT_S16;
    data.buffer.pitch.numPlanes = 1;
    data.buffer.pitch.planes[0].pixelType =
        vpiImageFormatGetPlanePixelType(data.buffer.pitch.format, 0);
    data.buffer.pitch.planes[0].width = w;
    data.buffer.pitch.planes[0].height = h;
    data.buffer.pitch.planes[0].pitchBytes = w * 2;
    cudaMalloc((void**)&m_tcudaptr, w * h * 2);
    data.buffer.pitch.planes[0].data = m_tcudaptr;
    CHECK_STATUS(vpiImageCreateWrapper(&data, nullptr, 0, &m_tdisparity));
}

bool Stereo::GetDisparity(cv::Mat& left, cv::Mat& right, cv::Mat& disparity)
{
    VPIImageData data;
    data.bufferType = VPI_IMAGE_BUFFER_HOST_PITCH_LINEAR;
    data.buffer.pitch.format = VPI_IMAGE_FORMAT_U8;
    data.buffer.pitch.numPlanes = 1;
    data.buffer.pitch.planes[0].pixelType =
        vpiImageFormatGetPlanePixelType(data.buffer.pitch.format, 0);
    data.buffer.pitch.planes[0].width = left.cols;
    data.buffer.pitch.planes[0].height = left.rows;
    data.buffer.pitch.planes[0].pitchBytes = left.step;
    data.buffer.pitch.planes[0].data = left.ptr(0);
    if (leftimg)
    {
        CHECK_STATUS(vpiImageSetWrapper(leftimg, &data));
    }
    else
    {
        CHECK_STATUS(vpiImageCreateWrapper(&data, nullptr, 0, &leftimg));
    }
    data.buffer.pitch.planes[0].pitchBytes = right.step;
    data.buffer.pitch.planes[0].data = right.ptr(0);
    if (rightimg)
    {
        CHECK_STATUS(vpiImageSetWrapper(rightimg, &data));
    }
    else
    {
        CHECK_STATUS(vpiImageCreateWrapper(&data, nullptr, 0, &rightimg));
    }
    return Process(disparity);
}

bool Stereo::GetDisparity(int left, int right, cv::Mat& disparity)
{
    VPIImageData data;
    memset(&data, 0, sizeof(data));
    data.bufferType = VPI_IMAGE_BUFFER_NVBUFFER;
    data.buffer.fd = left;
    if (leftimg)
    {
        CHECK_STATUS(vpiImageSetWrapper(leftimg, &data));
    }
    else
    {
        CHECK_STATUS(vpiImageCreateWrapper(&data, nullptr, 0, &leftimg));
    }
    data.buffer.fd = right;
    if (rightimg)
    {
        CHECK_STATUS(vpiImageSetWrapper(rightimg, &data));
    }
    else
    {
        CHECK_STATUS(vpiImageCreateWrapper(&data, nullptr, 0, &rightimg));
    }
    return Process(disparity);
}

bool Stereo::Process(cv::Mat& disparity)
{
    // Convert opencv input to temporary grayscale format using CUDA
    VPIConvertImageFormatParams convParams;
    CHECK_STATUS(vpiInitConvertImageFormatParams(&convParams));

    CHECK_STATUS(vpiSubmitConvertImageFormat(m_stream, VPI_BACKEND_CUDA, leftimg, ttleft, &convParams));
    CHECK_STATUS(vpiSubmitConvertImageFormat(m_stream, VPI_BACKEND_CUDA, rightimg, ttright, &convParams));
    CHECK_STATUS(vpiSubmitConvertImageFormat(m_stream, VPI_BACKEND_CUDA, ttleft, tmpLeft, &convParams));
    CHECK_STATUS(vpiSubmitConvertImageFormat(m_stream, VPI_BACKEND_CUDA, ttright, tmpRight, &convParams));
    // Do both scale and final image format conversion on VIC.
    CHECK_STATUS(
        vpiSubmitRescale(m_stream, VPI_BACKEND_VIC, tmpLeft, m_stereoLeft, VPI_INTERP_LINEAR, VPI_BORDER_CLAMP, 0));
    CHECK_STATUS(vpiSubmitRescale(m_stream, VPI_BACKEND_VIC, tmpRight, m_stereoRight, VPI_INTERP_LINEAR,
                                VPI_BORDER_CLAMP, 0));
    CHECK_STATUS(vpiSubmitStereoDisparityEstimator(m_stream, VPI_BACKEND_OFA, m_stereo, m_stereoLeft, m_stereoRight, m_disparity,
                                                NULL, NULL));
    // Wait until the algorithm finishes processing
    CHECK_STATUS(vpiSubmitConvertImageFormat(m_stream, VPI_BACKEND_VIC, m_disparity, m_tdisparity, &convParams));
    CHECK_STATUS(vpiStreamSync(m_stream));
    disparity = cv::Mat(m_height, m_width, CV_16UC1);
    void *dstDevicePtr = nullptr;
    cudaHostRegister(disparity.ptr(0), disparity.cols * disparity.rows * 2, cudaHostRegisterMapped);
    cudaHostGetDevicePointer(&dstDevicePtr, disparity.ptr(0), 0);
    // dim3 blocks(
    //     DIVUP(disparity.cols, THREADS_PER_BLOCK),
    //     DIVUP(disparity.rows, THREADS_PER_BLOCK));
    // dim3 threads(THREADS_PER_BLOCK, THREADS_PER_BLOCK);
    // DisparityProcess<<<blocks, threads, 0, m_streamWaiter>>>
    //     (dstDevicePtr, disparity.cols, m_tcudaptr,
    //     disparity.cols, disparity.cols, disparity.rows, 255.0 / (int)m_maxDisparity);
    cudaStreamSynchronize(m_streamWaiter);
    cudaMemcpy(dstDevicePtr, m_tcudaptr, disparity.cols * disparity.rows * 2, cudaMemcpyDeviceToDevice);
    cudaHostUnregister(disparity.ptr(0));
    // Done handling output, don't forget to unlock it.
    return true;
}

Stereo::~Stereo()
{
    vpiImageDestroy(tmpLeft);
    vpiImageDestroy(tmpRight);
    vpiImageDestroy(leftimg);
    vpiImageDestroy(rightimg);
    vpiImageDestroy(m_stereoRight);
    vpiImageDestroy(m_stereoLeft);
    vpiImageDestroy(m_disparity);
    vpiStreamDestroy(m_stream);
    vpiPayloadDestroy(m_stereo);
}
