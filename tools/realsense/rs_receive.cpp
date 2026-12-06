// Read SDK frames and inspect their fields and pixel buffers. No GUI is needed.
#include <librealsense2/rs.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

void describe_frame(std::ostream& out, const rs2::video_frame& frame)
{
    const auto profile = frame.get_profile().as<rs2::video_stream_profile>();
    const auto intrinsics = profile.get_intrinsics();
    const auto* bytes = static_cast<const unsigned char*>(frame.get_data());
    const int payload_bytes = frame.get_stride_in_bytes() * frame.get_height();
    const int x = frame.get_width() / 2;
    const int y = frame.get_height() / 2;

    out << std::fixed << std::setprecision(6)
        << "\nstream=" << rs2_stream_to_string(profile.stream_type())
        << "  stream_index=" << profile.stream_index()
        << "  format=" << rs2_format_to_string(profile.format()) << '\n'
        << "frame_number=" << frame.get_frame_number()
        << "  timestamp_ms=" << frame.get_timestamp()
        << "  timestamp_domain="
        << rs2_timestamp_domain_to_string(frame.get_frame_timestamp_domain()) << '\n'
        << "width=" << frame.get_width() << "  height=" << frame.get_height()
        << "  fps=" << profile.fps()
        << "  stride_bytes=" << frame.get_stride_in_bytes()
        << "  bits_per_pixel=" << frame.get_bits_per_pixel()
        << "  payload_bytes=" << payload_bytes << '\n'
        << "intrinsics: fx=" << intrinsics.fx << "  fy=" << intrinsics.fy
        << "  ppx=" << intrinsics.ppx << "  ppy=" << intrinsics.ppy
        << "  distortion_model=" << rs2_distortion_to_string(intrinsics.model)
        << "  coeffs=[";
    for (int i = 0; i < 5; ++i)
        out << (i ? ", " : "") << intrinsics.coeffs[i];
    out << "]\nfirst_32_pixel_bytes_hex=";
    for (int i = 0; i < std::min(32, payload_bytes); ++i)
        out << std::hex << std::setw(2) << std::setfill('0') << int(bytes[i]) << ' ';
    out << std::dec << std::setfill(' ') << '\n';

    if (const auto depth = frame.as<rs2::depth_frame>())
    {
        uint16_t raw;
        std::memcpy(&raw, bytes + y * frame.get_stride_in_bytes() + x * 2, sizeof(raw));
        const float scale = depth.get_units();
        out << "depth_scale_m_per_unit=" << scale << '\n'
            << "center_pixel: x=" << x << "  y=" << y << "  raw_z16=" << raw
            << "  depth_m=" << raw * scale << '\n';
    }
    else
    {
        const auto* pixel = bytes + y * frame.get_stride_in_bytes() + x * 3;
        out << "center_pixel: x=" << x << "  y=" << y << "  RGB=["
            << int(pixel[0]) << ", " << int(pixel[1]) << ", " << int(pixel[2]) << "]\n";
    }

    const std::pair<rs2_frame_metadata_value, const char*> fields[] = {
        {RS2_FRAME_METADATA_FRAME_COUNTER, "device_frame_counter"},
        {RS2_FRAME_METADATA_FRAME_TIMESTAMP, "device_frame_timestamp_us"},
        {RS2_FRAME_METADATA_SENSOR_TIMESTAMP, "sensor_exposure_midpoint_us"},
        {RS2_FRAME_METADATA_ACTUAL_EXPOSURE, "actual_exposure_us"},
        {RS2_FRAME_METADATA_GAIN_LEVEL, "gain_level"},
        {RS2_FRAME_METADATA_AUTO_EXPOSURE, "auto_exposure"},
        {RS2_FRAME_METADATA_ACTUAL_FPS, "actual_fps_x1000"},
    };
    out << "metadata:\n";
    for (const auto& [id, name] : fields)
    {
        out << "  " << name << '=';
        if (frame.supports_frame_metadata(id))
            out << frame.get_frame_metadata(id);
        else
            out << "unavailable";
        out << '\n';
    }
}

void save_buffer(const std::filesystem::path& path, const rs2::video_frame& frame)
{
    std::ofstream file;
    file.exceptions(std::ios::failbit | std::ios::badbit);
    file.open(path, std::ios::binary);
    file.write(static_cast<const char*>(frame.get_data()),
               frame.get_stride_in_bytes() * frame.get_height());
}

rs2::config make_config(const std::string& serial, const std::string& stream)
{
    rs2::config config;
    config.enable_device(serial);
    config.disable_all_streams();
    if (stream == "both" || stream == "color")
        config.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_RGB8, 30);
    if (stream == "both" || stream == "depth")
        config.enable_stream(RS2_STREAM_DEPTH, 640, 480, RS2_FORMAT_Z16, 30);
    return config;
}

int main(int argc, char** argv)
try
{
    const std::string usage =
        "Usage: rs_receive --list (or -l)\n"
        "       rs_receive SERIAL [FRAMESETS=3] [OUTPUT_DIR] [--stream both|color|depth]\n"
        "Default: both streams at 640x480 / 30 fps; color RGB8, depth Z16.\n"
        "Fields are always printed. With OUTPUT_DIR, the first frameset is also saved.\n";
    if (argc > 1 && std::string(argv[1]) == "--help")
    {
        std::cout << usage;
        return 0;
    }

    std::string stream = "both";
    std::vector<std::string> arguments;
    for (int i = 1; i < argc; ++i)
    {
        if (std::string(argv[i]) == "--stream")
        {
            if (++i == argc)
                throw std::invalid_argument("--stream needs both, color or depth");
            stream = argv[i];
        }
        else
            arguments.emplace_back(argv[i]);
    }
    if (stream != "both" && stream != "color" && stream != "depth")
        throw std::invalid_argument("--stream must be both, color or depth");
    if (arguments.size() > 3)
        throw std::invalid_argument(usage);

    rs2::context context;
    if (arguments.empty() || arguments[0] == "--list" || arguments[0] == "-l")
    {
        const auto devices = context.query_devices();
        std::cout << "Connected cameras: " << devices.size() << '\n';
        for (const auto& device : devices)
            std::cout << "serial=" << device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER)
                      << "  name=" << device.get_info(RS2_CAMERA_INFO_NAME) << '\n';
        std::cout << usage;
        return 0;
    }

    const std::string serial = arguments[0];
    const int count = arguments.size() > 1 ? std::stoi(arguments[1]) : 3;
    if (count < 1)
        throw std::invalid_argument("FRAMESETS must be at least 1");
    const std::filesystem::path output = arguments.size() > 2 ? arguments[2] : "";
    rs2::pipeline pipeline(context);
    const auto config = make_config(serial, stream);
    const auto active = pipeline.start(config);
    const auto device = active.get_device();
    if (!output.empty())
        std::filesystem::create_directories(output);
    std::cout << "librealsense SDK frame fields\n"
              << "serial=" << serial << "  name=" << device.get_info(RS2_CAMERA_INFO_NAME)
              << "  firmware=" << device.get_info(RS2_CAMERA_INFO_FIRMWARE_VERSION) << '\n'
              << "requested_streams=" << stream << "  waiting for frames...\n" << std::flush;

    for (int i = 0; i < count; ++i)
    {
        const auto frames = pipeline.wait_for_frames(10000);
        const auto host_ms = std::chrono::duration<double, std::milli>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        std::ostringstream report;
        report << std::fixed << std::setprecision(3)
               << "\n=== frameset " << i + 1 << " ===\nserial=" << serial
               << "  host_received_unix_ms=" << host_ms << '\n';
        for (const auto& frame : frames)
            describe_frame(report, frame.as<rs2::video_frame>());
        std::cout << report.str() << std::flush;
        if (i == 0 && !output.empty())
        {
            for (const auto& frame : frames)
            {
                const auto suffix = frame.get_profile().stream_type() == RS2_STREAM_COLOR
                    ? "_color.rgb8" : "_depth.z16";
                save_buffer(output / (serial + suffix), frame.as<rs2::video_frame>());
            }
            std::ofstream info;
            info.exceptions(std::ios::failbit | std::ios::badbit);
            info.open(output / (serial + "_fields.txt"));
            info << report.str();
            std::cout << "First frame buffers and field report saved in " << output << '\n';
        }
    }
    pipeline.stop();
    return 0;
}
catch (const rs2::error& error)
{
    std::cerr << "RealSense: " << error.what() << "\nAPI: " << error.get_failed_function() << '\n';
    return 1;
}
catch (const std::exception& error)
{
    std::cerr << error.what() << '\n';
    return 1;
}
