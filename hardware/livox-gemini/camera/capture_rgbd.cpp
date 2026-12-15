#include <libobsensor/ObSensor.hpp>

#include <array>
#include <cstring>
#include <chrono>
#include <cmath>
#include <limits>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
void write_intrinsics(std::ostream& output, const OBCameraIntrinsic& k, const OBCameraDistortion& d) {
    output << "{\"width\":" << k.width << ",\"height\":" << k.height
           << ",\"fx\":" << k.fx << ",\"fy\":" << k.fy
           << ",\"cx\":" << k.cx << ",\"cy\":" << k.cy
           << ",\"distortion_k1_k2_p1_p2_k3_k4_k5_k6\":["
           << d.k1 << ',' << d.k2 << ',' << d.p1 << ',' << d.p2 << ','
           << d.k3 << ',' << d.k4 << ',' << d.k5 << ',' << d.k6 << "]}";
}

template <typename T, std::size_t N>
void write_array(std::ostream& output, const T (&values)[N]) {
    output << '[';
    for (std::size_t index = 0; index < N; ++index) {
        if (index != 0) output << ',';
        output << values[index];
    }
    output << ']';
}

void stream_rgbd(ob::Pipeline& pipeline, bool timed, bool hd_color, bool hd_depth) {
    auto camera = pipeline.getCameraParam();
    if (hd_color) {
        camera.rgbIntrinsic.width = 1920;
        camera.rgbIntrinsic.height = 1080;
    }
    std::cout << std::setprecision(12) << "{\"depth_intrinsics\":";
    write_intrinsics(std::cout, camera.depthIntrinsic, camera.depthDistortion);
    std::cout << ",\"rgb_intrinsics\":";
    write_intrinsics(std::cout, camera.rgbIntrinsic, camera.rgbDistortion);
    std::cout << ",\"depth_to_rgb_rotation_row_major\":";
    write_array(std::cout, camera.transform.rot);
    std::cout << ",\"depth_to_rgb_translation_mm\":";
    write_array(std::cout, camera.transform.trans);
    std::cout << ",\"mirrored\":" << std::boolalpha << camera.isMirrored << "}\n" << std::flush;

    std::shared_ptr<ob::DepthFrame> depth;
    std::shared_ptr<ob::ColorFrame> color;
    std::shared_ptr<ob::ColorFrame> previous_color;
    bool pending_depth = false, pending_color = false;
    while (std::cout) {
        auto frames = pipeline.waitForFrames(700);
        if (!frames) continue;
        const auto next_depth = frames->depthFrame();
        const auto next_color = frames->colorFrame();
        if (next_depth && (!depth || next_depth->index() != depth->index())) {
            depth = next_depth;
            pending_depth = true;
        }
        if (next_color && (!color || next_color->index() != color->index())) {
            if (hd_depth) previous_color = color;
            color = next_color;
            pending_color = true;
        }
        if (!pending_depth || !pending_color) continue;
        auto paired_color = color;
        if (hd_depth) {
            // Use both adjacent color frames for each slower native depth frame.
            const int64_t target_us = static_cast<int64_t>(depth->systemTimeStampUs()) - 18000;
            const int64_t color_us = static_cast<int64_t>(color->systemTimeStampUs());
            if (color_us < target_us) continue;
            if (previous_color &&
                std::abs(static_cast<int64_t>(previous_color->systemTimeStampUs()) - target_us) < color_us - target_us) {
                paired_color = previous_color;
            }
        }
        if (depth->format() != OB_FORMAT_Y16 ||
            depth->dataSize() != std::size_t(depth->width()) * depth->height() * sizeof(uint16_t) ||
            depth->width() != static_cast<uint32_t>(camera.depthIntrinsic.width) || depth->height() != static_cast<uint32_t>(camera.depthIntrinsic.height) ||
            paired_color->width() != static_cast<uint32_t>(camera.rgbIntrinsic.width) || paired_color->height() != static_cast<uint32_t>(camera.rgbIntrinsic.height)) {
            throw std::runtime_error("RGB-D stream does not match its factory calibration");
        }
        const float scale_mm = depth->getValueScale();
        std::array<uint32_t, 4> header = {
            static_cast<uint32_t>(depth->dataSize()), static_cast<uint32_t>(paired_color->dataSize()),
            0, static_cast<uint32_t>(paired_color->format())
        };
        static_assert(sizeof(float) == sizeof(uint32_t));
        std::memcpy(&header[2], &scale_mm, sizeof(scale_mm));
        std::cout.write(reinterpret_cast<const char*>(header.data()), sizeof(header));
        if (timed) {
            const std::array<uint64_t, 4> stamps = {
                depth->timeStampUs(), paired_color->timeStampUs(),
                depth->systemTimeStampUs(), paired_color->systemTimeStampUs()
            };
            std::cout.write(reinterpret_cast<const char*>(stamps.data()), sizeof(stamps));
        }
        std::cout.write(static_cast<const char*>(depth->data()), header[0]);
        std::cout.write(static_cast<const char*>(paired_color->data()), header[1]);
        std::cout.flush();
        pending_depth = pending_color = false;
    }
}
}

int main(int argc, char** argv) try {
    if (argc != 2) {
        std::cerr << "usage: capture-rgbd OUTPUT_DIRECTORY or capture-rgbd --stream[-timed[-hd[-rgbd]]]\n";
        return 2;
    }
    const std::string mode(argv[1]);
    const bool hd_depth = mode == "--stream-timed-hd-rgbd";
    const bool hd_color = hd_depth || mode == "--stream-timed-hd";
    const bool timed = hd_color || mode == "--stream-timed";
    const bool stream = timed || mode == "--stream";
    const std::filesystem::path directory(argv[1]);
    if (stream) ob::Context::setLoggerToConsole(OB_LOG_SEVERITY_OFF);
    else std::filesystem::create_directories(directory);

    if (stream) std::cerr << "Opening Gemini device\n";
    ob::Pipeline pipeline;
    auto config = std::make_shared<ob::Config>();
    if (hd_depth) {
        auto depth_profiles = pipeline.getStreamProfileList(OB_SENSOR_DEPTH);
        config->enableStream(depth_profiles->getVideoStreamProfile(1280, 800, OB_FORMAT_Y11, 30));
    } else {
        config->enableVideoStream(OB_STREAM_DEPTH);
    }
    const auto profiles = pipeline.getStreamProfileList(OB_SENSOR_COLOR);
    std::shared_ptr<ob::VideoStreamProfile> color_profile;
    if (hd_color) {
        color_profile = profiles->getVideoStreamProfile(1920, 1080, OB_FORMAT_MJPG, 30);
    } else {
        try {
            color_profile = profiles->getVideoStreamProfile(640, 480, OB_FORMAT_MJPG, OB_FPS_ANY);
        } catch (const ob::Error&) {
            color_profile = profiles->getVideoStreamProfile(640, 480, OB_FORMAT_YUYV, OB_FPS_ANY);
        }
    }
    config->enableStream(color_profile);
    config->setAlignMode(ALIGN_DISABLE);
    if (stream) std::cerr << "Starting both camera streams\n";
    pipeline.start(config);
    if (stream) std::cerr << "Reading Gemini calibration\n";
    if (stream) {
        stream_rgbd(pipeline, timed, hd_color, hd_depth);
        pipeline.stop();
        return 0;
    }

    std::shared_ptr<ob::DepthFrame> depth;
    std::shared_ptr<ob::DepthFrame> last_depth;
    std::shared_ptr<ob::ColorFrame> color;
    std::shared_ptr<ob::ColorFrame> last_color;
    unsigned int frames_received = 0;
    unsigned int colors_received = 0;
    uint64_t best_difference = std::numeric_limits<uint64_t>::max();
    uint64_t last_depth_dequeue_us = 0;
    uint64_t last_color_dequeue_us = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline && colors_received < 50) {
        const auto frameset = pipeline.waitForFrames(700);
        if (!frameset) continue;
        const uint64_t dequeue_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        auto depth_frame = frameset->depthFrame();
        if (depth_frame && (!last_depth || depth_frame->index() != last_depth->index())) {
            last_depth = depth_frame;
            last_depth_dequeue_us = dequeue_us;
            ++frames_received;
        }
        auto color_frame = frameset->colorFrame();
        if (color_frame && (!last_color || color_frame->index() != last_color->index())) {
            last_color = color_frame;
            last_color_dequeue_us = dequeue_us;
            ++colors_received;
        }
        if (last_depth && last_color && colors_received >= 15) {
            const uint64_t rgb_time = last_color_dequeue_us;
            const uint64_t depth_time = last_depth_dequeue_us;
            const uint64_t difference = rgb_time > depth_time ? rgb_time - depth_time : depth_time - rgb_time;
            if (difference < best_difference) {
                depth = last_depth;
                color = last_color;
                best_difference = difference;
            }
        }
    }
    if (!color || best_difference > 50000) {
        throw std::runtime_error("No depth and RGB pair within 50 ms of host reception.");
    }
    std::ofstream color_file(directory / "color-native.bin", std::ios::binary);
    color_file.write(static_cast<const char*>(color->data()), color->dataSize());
    color_file.close();
    if (!color_file) throw std::runtime_error("Could not save the RGB frame.");
    if (!depth || depth->format() != OB_FORMAT_Y16) {
        throw std::runtime_error("The camera did not return a Y16 depth frame.");
    }

    const std::size_t pixel_count = std::size_t(depth->width()) * depth->height();
    const float scale = depth->getValueScale();
    if (depth->dataSize() != pixel_count * sizeof(uint16_t) || !std::isfinite(scale) || scale <= 0) {
        throw std::runtime_error("Unexpected depth buffer dimensions or invalid scale.");
    }
    const auto capture_us = depth->systemTimeStampUs();
    std::ofstream raw(directory / "depth-native.u16", std::ios::binary);
    raw.write(static_cast<const char*>(depth->data()), depth->dataSize());
    raw.close();
    if (!raw) throw std::runtime_error("Could not save the depth data.");

    std::ofstream metadata(directory / "depth-capture.json");
    metadata << std::setprecision(12)
             << "{\n  \"width\": " << depth->width() << ",\n  \"height\": " << depth->height()
             << ",\n  \"scale_mm\": " << scale << ",\n  \"frames_received\": " << frames_received
             << ",\n  \"host_receive_us\": " << capture_us
             << ",\n  \"device_capture_us\": " << depth->timeStampUs()
             << ",\n  \"color_width\": " << color->width()
             << ",\n  \"color_height\": " << color->height()
             << ",\n  \"color_format\": " << int(color->format())
             << ",\n  \"rgb_depth_host_dequeue_gap_us\": " << best_difference << "\n}\n";
    metadata.close();
    if (!metadata) throw std::runtime_error("Could not save capture metadata.");
    std::cout << "Depth frames received: " << frames_received << "; "
              << depth->width() << 'x' << depth->height() << ", " << scale << " mm per unit\n";

    try {
        const auto camera = pipeline.getCameraParam();
        std::ofstream calibration(directory / "gemini-factory-calibration.json");
        calibration << std::setprecision(12) << "{\n  \"source\": \"Orbbec SDK v1 device calibration\",\n  \"depth_intrinsics\": ";
        write_intrinsics(calibration, camera.depthIntrinsic, camera.depthDistortion);
        calibration << ",\n  \"rgb_intrinsics\": ";
        write_intrinsics(calibration, camera.rgbIntrinsic, camera.rgbDistortion);
        calibration << ",\n  \"depth_to_rgb_rotation_row_major\": ";
        write_array(calibration, camera.transform.rot);
        calibration << ",\n  \"depth_to_rgb_translation_mm\": ";
        write_array(calibration, camera.transform.trans);
        calibration << ",\n  \"mirrored\": " << std::boolalpha << camera.isMirrored << "\n}\n";
        calibration.close();
        if (!calibration) throw std::runtime_error("Could not save the factory calibration.");
        std::cout << "Saved the camera factory calibration.\n";
    } catch (const ob::Error& error) {
        std::cerr << "Factory parameter query: " << error.getMessage() << '\n';
    }

    pipeline.stop();
    return 0;
} catch (const ob::Error& error) {
    std::cerr << error.getMessage() << '\n';
    return 1;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
