#include <libobsensor/ObSensor.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

using Steady = std::chrono::steady_clock;
using Micros = std::chrono::microseconds;

int main(int argc, char** argv) try {
    if (argc < 3 || argc > 4 || (argc == 4 && std::string(argv[3]) != "--motion")) {
        std::cerr << "Usage: record-rgb-sync DIRECTORY DURATION_SECONDS [--motion]\n";
        return 2;
    }
    const std::filesystem::path directory(argv[1]);
    const double seconds = std::stod(argv[2]);
    if (!(seconds >= 3 && seconds <= 30)) {
        throw std::runtime_error("Capture duration must be between 3 and 30 seconds");
    }
    const bool record_images = argc == 4;
    std::filesystem::create_directories(directory);

    ob::Pipeline pipeline;
    auto config = std::make_shared<ob::Config>();
    const auto available = pipeline.getStreamProfileList(OB_SENSOR_COLOR);
    std::shared_ptr<ob::VideoStreamProfile> profile;
    try {
        profile = available->getVideoStreamProfile(640, 480, OB_FORMAT_MJPG, OB_FPS_ANY);
    } catch (const ob::Error&) {
        profile = available->getVideoStreamProfile(640, 480, OB_FORMAT_YUYV, OB_FPS_ANY);
    }
    const bool global_supported = pipeline.getDevice()->isGlobalTimestampSupported();
    config->enableStream(profile);
    pipeline.start(config);

    std::ofstream output(directory / "rgb-timestamps.csv");
    if (!output) throw std::runtime_error("Cannot write RGB timestamps");
    output << "index,device_us,sdk_host_us,global_us,dequeue_host_us,dequeue_steady_us,frame_file\n";
    const auto deadline = Steady::now() + std::chrono::duration<double>(seconds);
    std::uint64_t last_index = 0;
    unsigned int total = 0;
    while (Steady::now() < deadline) {
        const auto set = pipeline.waitForFrames(500);
        const auto host = std::chrono::duration_cast<Micros>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        const auto steady = std::chrono::duration_cast<Micros>(Steady::now().time_since_epoch()).count();
        const auto frame = set ? set->colorFrame() : nullptr;
        if (!frame || (total && frame->index() == last_index)) continue;
        last_index = frame->index();
        const auto global = global_supported ? frame->globalTimeStampUs() : 0;
        std::string file_name;
        if (record_images) {
            const auto suffix = frame->format() == OB_FORMAT_MJPG ? ".jpg" : ".yuyv";
            file_name = "rgb-" + std::to_string(last_index) + suffix;
            std::ofstream bytes(directory / file_name, std::ios::binary);
            bytes.write(static_cast<const char*>(frame->data()), frame->dataSize());
            if (!bytes) throw std::runtime_error("Could not save RGB frame");
        }
        output << last_index << ',' << frame->timeStampUs() << ',' << frame->systemTimeStampUs()
               << ',' << global << ',' << host << ',' << steady << ',' << file_name << '\n';
        ++total;
    }
    std::ofstream metadata(directory / "rgb-stream.json");
    if (!metadata) throw std::runtime_error("Cannot write RGB stream metadata");
    metadata << "{\"width\":" << profile->width() << ",\"height\":" << profile->height()
             << ",\"fps\":" << profile->fps() << ",\"global_timestamp_supported\":"
             << (global_supported ? "true" : "false") << ",\"frame_count\":" << total << "}\n";
    pipeline.stop();
    if (total < 15 || !output || !metadata) throw std::runtime_error("Insufficient valid RGB frames");
    return 0;
} catch (const ob::Error& error) {
    std::cerr << error.getMessage() << '\n';
    return 1;
} catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
}
