#pragma once

#include "NvUtils.h"
#include "NvBufSurface.h"
#include "NvJpegEncoder.h"

class NvJpgenc
{
public:
    NvJpgenc(uint32_t w = 1920, uint32_t h = 1536) : m_width(w), m_height(h)
    {
        NvBufSurf::NvCommonAllocateParams param;
        param.width = w;
        param.height = h;
        param.layout = NVBUF_LAYOUT_BLOCK_LINEAR;
        param.memType = NVBUF_MEM_SURFACE_ARRAY;
        param.colorFormat = NVBUF_COLOR_FORMAT_YUV420;
        param.memtag = NvBufSurfaceTag_VIDEO_CONVERT;
        if (NvBufSurf::NvAllocate(&param, 1, &m_outdmabuf))
        {
            std::cerr << "Error in creating the input buffer." << std::endl;
            exit(1);
        }
        param.width = w / 3;
        param.height = h / 3;
        param.layout = NVBUF_LAYOUT_PITCH;
        param.memType = NVBUF_MEM_SURFACE_ARRAY;
        param.colorFormat = NVBUF_COLOR_FORMAT_GRAY8;
        param.memtag = NvBufSurfaceTag_VIDEO_CONVERT;
        if (NvBufSurf::NvAllocate(&param, 1, &m_graybuf))
        {
            std::cerr << "Error in creating the input buffer." << std::endl;
            exit(1);
        }
        m_jpegenc = NvJPEGEncoder::createJPEGEncoder("jpenenc");
        m_jpegenc->setCropRect(0,0,w,h);
        m_out_buf = new unsigned char[w * h * 3 / 2];
        memset(&m_tparam, 0, sizeof(m_tparam));
        m_tparam.src_top = 0;
        m_tparam.src_left = 0;
        m_tparam.src_width = w;
        m_tparam.src_height = h;
        m_tparam.dst_top = 0;
        m_tparam.dst_left = 0;
        m_tparam.dst_width = w;
        m_tparam.dst_height = h;
        m_tparam.flag = (NvBufSurfTransform_Transform_Flag)(NVBUFSURF_TRANSFORM_FILTER | NVBUFSURF_TRANSFORM_FLIP);
        m_tparam.flip = NvBufSurfTransform_Rotate180;
        m_tparam.filter = NvBufSurfTransformInter_Nearest;
    }

    std::shared_ptr<uint8_t> ReadGray(uint32_t& width, uint32_t& height)
    {
        std::shared_ptr<uint8_t> data(new uint8_t[m_width*m_height]);
        NvBufSurface *nvbuf_surf = 0;
        NvBufSurfaceFromFd(m_outdmabuf, (void**)(&nvbuf_surf));
        NvBufSurface2Raw(nvbuf_surf, 0, 0, m_width, m_height, data.get());
        width = m_width;
        height = m_height;
        return data;
    }

    int ReadGray(int dmabuf)
    {
        NvBufSurf::NvCommonTransformParams param = m_tparam;
        param.dst_width /= 3;
        param.dst_height /= 3;
        param.flag = (NvBufSurfTransform_Transform_Flag)(NVBUFSURF_TRANSFORM_FILTER);
        if (NvBufSurf::NvTransform(&param, m_outdmabuf, m_graybuf))
        {
            std::cerr << "NvTransform faild." << std::endl;
            return -1;
        }
        return m_graybuf;
    }

    int Encode(int dmabuf, std::vector<uint8_t>& jpgout, int quality = 50)
    {
        if (NvBufSurf::NvTransform(&m_tparam, dmabuf, m_outdmabuf))
        {
            std::cerr << "NvTransform faild." << std::endl;
            return -1;
        }
        unsigned long size = m_width * m_height * 3 / 2;
        if (m_jpegenc->encodeFromFd(m_outdmabuf, JCS_YCbCr, &m_out_buf, size, quality))
        {
            std::cerr << "encodeFromFd faild." << std::endl;
            return -1;
        }
        if (size > m_width * m_height * 3 / 2)
        {
            std::cerr << "error size:" << size << std::endl;
            return -1;
        }
        jpgout.clear();
        jpgout.assign(m_out_buf, m_out_buf + size);
        return 0;
    }

private:

    NvBufSurf::NvCommonTransformParams m_tparam;
    int m_outdmabuf, m_graybuf;
    unsigned char *m_out_buf;
    uint32_t m_width, m_height;
    NvJPEGEncoder *m_jpegenc;
};