#include "GPub.h"
#include <dlfcn.h>

namespace {

const char* kCreate     = "PublisherCreate";
const char* kStart      = "PublisherStart";
const char* kStop       = "PublisherStop";
const char* kFree       = "PublisherFree";
const char* kPushImage  = "PublisherPushImage";

}  // namespace

void* GPub::lib_ = nullptr;
GPub::FnCreate GPub::fn_create_ = nullptr;
GPub::FnStart GPub::fn_start_ = nullptr;
GPub::FnStop GPub::fn_stop_ = nullptr;
GPub::FnFree GPub::fn_free_ = nullptr;
GPub::FnPushImage GPub::fn_push_image_ = nullptr;

GPub::GPub() {
    open("/opt/deeproute/robot/tools/libgstreamer_publisher.so");
}

GPub::~GPub() {
    if (handle_ >= 0) {
        stop();
        free();
    }
    // do not close() here: lib_ is static, would unload for all instances
}

bool GPub::open(const char* lib_path) {
    if (lib_) return true;
    err_.clear();
    lib_ = dlopen(lib_path, RTLD_NOW | RTLD_LOCAL);
    if (!lib_) {
        err_ = dlerror() ? dlerror() : "dlopen failed";
        return false;
    }
    fn_create_ = reinterpret_cast<FnCreate>(dlsym(lib_, kCreate));
    fn_start_  = reinterpret_cast<FnStart>(dlsym(lib_, kStart));
    fn_stop_   = reinterpret_cast<FnStop>(dlsym(lib_, kStop));
    fn_free_   = reinterpret_cast<FnFree>(dlsym(lib_, kFree));
    fn_push_image_ = reinterpret_cast<FnPushImage>(dlsym(lib_, kPushImage));
    if (!fn_create_ || !fn_start_ || !fn_stop_ || !fn_free_ || !fn_push_image_) {
        err_ = dlerror() ? dlerror() : "dlsym failed";
        close();
        return false;
    }
    return true;
}

void GPub::close() {
    if (lib_) {
        dlclose(GPub::lib_);
        lib_ = nullptr;
    }
    GPub::fn_create_     = nullptr;
    GPub::fn_start_      = nullptr;
    GPub::fn_stop_       = nullptr;
    GPub::fn_free_       = nullptr;
    GPub::fn_push_image_ = nullptr;
    err_.clear();
}

int GPub::create(const char* url, const char* token, const char* pipeline_str, bool use_appsrc) {
    if (!GPub::lib_ || !GPub::fn_create_) {
        err_ = "library not open or PublisherCreate not resolved";
        return -1;
    }
    if (handle_ >= 0) {
        err_ = "publisher already created; call free() first";
        return -1;
    }
    // C API takes non-const char*; we need mutable copies for the call.
    std::string u(url ? url : "");
    std::string t(token ? token : "");
    std::string p(pipeline_str ? pipeline_str : "");
    int h = GPub::fn_create_(u.empty() ? nullptr : &u[0],
                       t.empty() ? nullptr : &t[0],
                       p.empty() ? nullptr : &p[0],
                       use_appsrc ? 1 : 0);
    if (h >= 0) handle_ = h;
    return h;
}

int GPub::start() {
    if (!GPub::fn_start_) {
        err_ = "library not open or PublisherStart not resolved";
        return -1;
    }
    if (handle_ < 0) {
        err_ = "no publisher handle; call create() first";
        return -1;
    }
    return GPub::fn_start_(handle_);
}

void GPub::stop() {
    if (GPub::fn_stop_ && handle_ >= 0) {
        GPub::fn_stop_(handle_);
    }
}

void GPub::free() {
    if (GPub::fn_free_ && handle_ >= 0) {
        GPub::fn_free_(handle_);
        handle_ = -1;
    }
}

int GPub::pushImage(const unsigned char* data, int size, int width, int height,
                    const char* format, uint64_t pts) {
    if (!GPub::fn_push_image_) {
        err_ = "library not open or PublisherPushImage not resolved";
        return -1;
    }
    if (handle_ < 0) {
        err_ = "no publisher handle";
        return -1;
    }
    std::string fmt(format ? format : "");
    return GPub::fn_push_image_(handle_,
                          const_cast<unsigned char*>(data),
                          size, width, height,
                          fmt.empty() ? nullptr : &fmt[0],
                          pts);
}
