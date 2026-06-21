#ifndef GPUB_H
#define GPUB_H

#include <cstdint>
#include <string>

/**
 * C++ wrapper for libgstreamer_publisher.so via dlopen.
 * Publish GStreamer pipeline (or app-sourced frames) to LiveKit.
 */
class GPub {
public:
    GPub();
    ~GPub();

    /** Load the shared library. lib_path e.g. "libgstreamer_publisher.so". Returns true on success. */
    bool open(const char* lib_path = "libgstreamer_publisher.so");

    /** Unload the library. Idempotent. */
    void close();

    /** True if open() succeeded and library is loaded. */
    bool isOpen() const { return lib_ != nullptr; }

    /**
     * Create a publisher. use_appsrc: true to feed frames via pushImage().
     * Returns handle >= 0 on success, -1 on error.
     */
    int create(const char* url, const char* token, const char* pipeline_str, bool use_appsrc = false);

    /** Start the publisher (joins room, runs pipeline). Returns 0 on success, -1 if handle invalid. */
    int start();

    /** Stop the publisher and disconnect. */
    void stop();

    /** Release the publisher handle. Call after stop() when done. */
    void free();

    /**
     * Push a raw video frame to appsrc. Valid only when create() was called with use_appsrc=true.
     * format: e.g. "I420", "RGB", "RGBA". pts: presentation time in nanoseconds.
     * Returns 0 on success, -1 on error.
     */
    int pushImage(const unsigned char* data, int size, int width, int height,
                  const char* format, uint64_t pts);

    /** Last error message (e.g. from dlerror). */
    const char* lastError() const { return err_.c_str(); }

    /** Current handle (-1 when none). */
    int handle() const { return handle_; }

private:
    // Function pointer types (match libgstreamer_publisher.h)
    using FnCreate = int(*)(char*, char*, char*, int);
    using FnStart  = int(*)(int);
    using FnStop   = void(*)(int);
    using FnFree   = void(*)(int);
    using FnPushImage = int(*)(int, unsigned char*, int, int, int, char*, uint64_t);

    static void* lib_;
    static FnCreate fn_create_;
    static FnStart fn_start_;
    static FnStop fn_stop_;
    static FnFree fn_free_;
    static FnPushImage fn_push_image_;

    int handle_ = -1;
    std::string err_;
};

#endif
