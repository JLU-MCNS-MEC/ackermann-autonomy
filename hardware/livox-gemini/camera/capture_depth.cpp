#include <libobsensor/ObSensor.hpp>

#include <chrono>
#include <cmath>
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
}

int main(int argc, char** argv) try {
    if (argc != 2) {
        std::cerr << "usage: capture-depth OUTPUT_DIRECTORY\n";
        return 2;
    }
    const std::filesystem::path directory(argv[1]);
    std::filesystem::create_directories(directory);

    ob::Pipeline pipeline;
    auto config = std::make_shared<ob::Config>();
    config->enableVideoStream(OB_STREAM_DEPTH);
    pipeline.start(config);

    std::shared_ptr<ob::DepthFrame> depth;
    unsigned int frames_received = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(9);
    while (std::chrono::steady_clock::now() < deadline && frames_received < 24) {
        const auto frameset = pipeline.waitForFrames(800);
        if (frameset && frameset->depthFrame()) {
            depth = frameset->depthFrame();
            ++frames_received;
        }
    }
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
             << ",\n  \"device_capture_us\": " << depth->timeStampUs() << "\n}\n";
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
