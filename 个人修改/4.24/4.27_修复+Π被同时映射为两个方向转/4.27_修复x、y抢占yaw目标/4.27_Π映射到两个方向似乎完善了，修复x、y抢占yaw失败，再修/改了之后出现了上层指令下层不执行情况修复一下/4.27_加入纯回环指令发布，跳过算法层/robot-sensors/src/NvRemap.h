#pragma once

#include <vpi/Image.h>
#include <vpi/LensDistortionModels.h>
#include <vpi/Status.h>
#include <vpi/Stream.h>
#include <vpi/algo/ConvertImageFormat.h>
#include <vpi/algo/Remap.h>

class NvRemap
{
public:
    NvRemap(uint32_t w, uint32_t h, int multiple, cv::Mat Ke, cv::Mat De, cv::Mat Re, cv::Mat Kn, bool online = false, bool isFisheye = false)
        : m_width(w), m_height(h)
    {
        VPIWarpMap map = {};
        VPICameraIntrinsic nvK, nvKn;
        VPICameraExtrinsic nvX;

        vpiStreamCreate(VPI_BACKEND_CUDA, &m_stream);
        map.grid.numHorizRegions  = 1;
        map.grid.numVertRegions   = 1;
        map.grid.regionWidth[0]   = w * multiple;
        map.grid.regionHeight[0]  = h * multiple;
        map.grid.horizInterval[0] = 1;
        map.grid.vertInterval[0]  = 1;
        vpiWarpMapAllocData(&map);
        for (int i = 0; i < 2; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                nvK[i][j] = static_cast<float>(Ke.at<double>(i, j));
                nvKn[i][j] = static_cast<float>(Kn.at<double>(i, j));
            }
        }
        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
                nvX[i][j] = static_cast<float>(Re.at<double>(i, j));
            nvX[i][3] = 0;
        }
        if (isFisheye)
        {
            VPIFisheyeLensDistortionModel distModel = {};
            distModel.mapping = VPI_FISHEYE_EQUIDISTANT;
            distModel.k1      = static_cast<float>(De.at<double>(0));
            distModel.k2      = static_cast<float>(De.at<double>(1));
            distModel.k3      = static_cast<float>(De.at<double>(2));
            distModel.k4      = static_cast<float>(De.at<double>(3));
            vpiWarpMapGenerateFromFisheyeLensDistortionModel(nvK, nvX, nvKn, &distModel, &map);
        }
        else
        {
            VPIPolynomialLensDistortionModel distModel = {};
            distModel.k1 = static_cast<float>(De.at<double>(0));
            distModel.k2 = static_cast<float>(De.at<double>(1));
            distModel.p1 = static_cast<float>(De.at<double>(2));
            distModel.p2 = static_cast<float>(De.at<double>(3));
            distModel.k3 = static_cast<float>(De.at<double>(4));
            distModel.k4 = distModel.k5 = distModel.k6 = 0;
            vpiWarpMapGenerateFromPolynomialLensDistortionModel(nvK, nvX, nvKn, &distModel, &map);
        }
        vpiCreateRemap(VPI_BACKEND_CUDA, &map, &m_remap);
        vpiWarpMapFreeData(&map);
        NvBufSurf::NvCommonAllocateParams param;
        param.width = w * multiple;
        param.height = h * multiple;
        param.layout = NVBUF_LAYOUT_PITCH;
        param.memType = NVBUF_MEM_SURFACE_ARRAY;
        param.colorFormat = NVBUF_COLOR_FORMAT_NV12;
        param.memtag = NvBufSurfaceTag_VIDEO_CONVERT;
        if (NvBufSurf::NvAllocate(&param, 2, m_outdmabuf))
        {
            std::cerr << "Error in creating the input buffer." << std::endl;
            exit(1);
        }
        param.width = w;
        param.height = h;
        param.colorFormat = NVBUF_COLOR_FORMAT_RGB;
        if (NvBufSurf::NvAllocate(&param, 1, &m_outdmabuf[2]))
        {
            std::cerr << "Error in creating the input buffer." << std::endl;
            exit(1);
        }
        VPIImageData imgData;
        memset(&imgData, 0, sizeof(imgData));
        imgData.bufferType = VPI_IMAGE_BUFFER_NVBUFFER;
        imgData.buffer.fd = m_outdmabuf[0];
        vpiImageCreateWrapper(&imgData, nullptr, 0, &m_srcImage);
        imgData.buffer.fd = m_outdmabuf[1];
        vpiImageCreateWrapper(&imgData, nullptr, 0, &m_dstImage);

        memset(&m_tparam, 0, sizeof(m_tparam));
        m_tparam.src_top = 0;
        m_tparam.src_left = 0;
        m_tparam.src_width = w * multiple;
        m_tparam.src_height = h * multiple;
        m_tparam.dst_top = 0;
        m_tparam.dst_left = 0;
        m_tparam.dst_width = w * multiple;
        m_tparam.dst_height = h * multiple;
        m_tparam.flag = (NvBufSurfTransform_Transform_Flag)(NVBUFSURF_TRANSFORM_FILTER);
        m_tparam.filter = NvBufSurfTransformInter_Nearest;
        if (online)
        {
            m_tparam.flag = (NvBufSurfTransform_Transform_Flag)(NVBUFSURF_TRANSFORM_FILTER | NVBUFSURF_TRANSFORM_FLIP);
            m_tparam.flip = NvBufSurfTransform_Rotate180;
        }
    }

    int Remap(int fd)
    {
        if (NvBufSurf::NvTransform(&m_tparam, fd, m_outdmabuf[0]))
        {
            std::cerr << "Remap NvTransform faild." << std::endl;
            return -1;
        }
        vpiSubmitRemap(m_stream, VPI_BACKEND_CUDA, m_remap, m_srcImage, m_dstImage,
            VPI_INTERP_CATMULL_ROM, VPI_BORDER_ZERO, 0);
        vpiStreamSync(m_stream);
        NvBufSurf::NvCommonTransformParams param = m_tparam;
        param.dst_width = m_width;
        param.dst_height = m_height;
        param.flag = (NvBufSurfTransform_Transform_Flag)(NVBUFSURF_TRANSFORM_FILTER);
        if (NvBufSurf::NvTransform(&param, m_outdmabuf[1], m_outdmabuf[2]))
            std::cerr << "NvTransform faild." << std::endl;
        return m_outdmabuf[2];
    }

    void SetInput(int fd)
    {
        if (NvBufSurf::NvTransform(&m_tparam, fd, m_outdmabuf[0]))
        {
            std::cerr << "SetInput NvTransform faild." << std::endl;
        }
    }

    int Remap()
    {
        vpiSubmitRemap(m_stream, VPI_BACKEND_CUDA, m_remap, m_srcImage, m_dstImage,
        VPI_INTERP_CATMULL_ROM, VPI_BORDER_ZERO, 0);
        vpiStreamSync(m_stream);
        NvBufSurf::NvCommonTransformParams param = m_tparam;
        param.dst_width = m_width;
        param.dst_height = m_height;
        param.flag = (NvBufSurfTransform_Transform_Flag)(NVBUFSURF_TRANSFORM_FILTER);

        NvBufSurfTransformConfigParams config_params;
        config_params.gpu_id = 0;
        config_params.compute_mode = NvBufSurfTransformCompute_GPU;
        cudaStreamCreateWithFlags(&(config_params.cuda_stream), cudaStreamNonBlocking);
        NvBufSurfTransformSetSessionParams (&config_params);
        if (NvBufSurf::NvTransform(&param, m_outdmabuf[1], m_outdmabuf[2]))
        {
            std::cerr << "Remap NvTransform faild." << std::endl;
        }
        cudaStreamSynchronize(config_params.cuda_stream);
        cudaStreamDestroy(config_params.cuda_stream);
        config_params.compute_mode = NvBufSurfTransformCompute_VIC;
        NvBufSurfTransformSetSessionParams (&config_params);
        return m_outdmabuf[2];
    }

private:
    NvBufSurf::NvCommonTransformParams m_tparam;
    int m_outdmabuf[3];
    uint32_t m_width, m_height;
    VPIImage m_srcImage = NULL, m_dstImage = NULL;
    VPIPayload m_remap = NULL;
    VPIStream m_stream = NULL;

};