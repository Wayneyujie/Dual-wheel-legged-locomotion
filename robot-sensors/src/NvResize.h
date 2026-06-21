#pragma once

class NvResize
{
public:
    NvResize(uint32_t w, uint32_t h, int multiple)
    {
        NvBufSurf::NvCommonAllocateParams param;
        param.width = w;
        param.height = h;
        param.layout = NVBUF_LAYOUT_PITCH;
        param.memType = NVBUF_MEM_SURFACE_ARRAY;
        param.colorFormat = NVBUF_COLOR_FORMAT_GRAY8;
        param.memtag = NvBufSurfaceTag_VIDEO_CONVERT;
        if (NvBufSurf::NvAllocate(&param, 1, &m_fd))
        {
            std::cerr << "Error in creating the input buffer." << std::endl;
            exit(1);
        }
        memset(&m_tparam, 0, sizeof(m_tparam));
        m_tparam.src_top = 0;
        m_tparam.src_left = 0;
        m_tparam.src_width = w * multiple;
        m_tparam.src_height = h * multiple;
        m_tparam.dst_top = 0;
        m_tparam.dst_left = 0;
        m_tparam.dst_width = w;
        m_tparam.dst_height = h;
        m_tparam.flag = (NvBufSurfTransform_Transform_Flag)(NVBUFSURF_TRANSFORM_FILTER);
        m_tparam.filter = NvBufSurfTransformInter_Nearest;
    }

    int Resize(int fd)
    {
        if (NvBufSurf::NvTransform(&m_tparam, fd, m_fd))
        {
            std::cerr << "NvTransform faild." << std::endl;
            return -1;
        }
        return m_fd;
    }

private:
    NvBufSurf::NvCommonTransformParams m_tparam;
    int m_fd;
};