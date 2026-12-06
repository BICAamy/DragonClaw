// Inspect options, then send one SDK control command and read its value back.
#include <librealsense2/rs.hpp>

#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

const std::map<std::string, rs2_option> options = {
    {"auto_exposure", RS2_OPTION_ENABLE_AUTO_EXPOSURE},
    {"exposure", RS2_OPTION_EXPOSURE},
    {"gain", RS2_OPTION_GAIN},
    {"brightness", RS2_OPTION_BRIGHTNESS},
    {"emitter", RS2_OPTION_EMITTER_ENABLED},
    {"laser_power", RS2_OPTION_LASER_POWER},
};

void describe_option(const rs2::sensor& sensor, const std::string& name, rs2_option id)
{
    const auto range = sensor.get_option_range(id);
    std::cout << "\noption=" << name << "  sdk_option_id=" << int(id)
              << "  current=" << sensor.get_option(id)
              << "  read_only=" << sensor.is_option_read_only(id) << '\n'
              << "range: min=" << range.min << "  max=" << range.max
              << "  step=" << range.step << "  default=" << range.def << '\n'
              << "description=" << sensor.get_option_description(id) << '\n';
}

int main(int argc, char** argv)
try
{
    const std::string usage =
        "Usage: rs_send --list\n"
        "       rs_send SERIAL color|depth [OPTION [VALUE]]\n"
        "Without VALUE: read only. With VALUE: set_option, then get_option.\n"
        "Options: auto_exposure, exposure, gain, brightness, emitter, laser_power\n"
        "Example: rs_send SERIAL color auto_exposure 1\n";
    if (argc > 1 && std::string(argv[1]) == "--help")
    {
        std::cout << usage;
        return 0;
    }
    rs2::context context;
    const auto devices = context.query_devices();
    if (argc == 1 || std::string(argv[1]) == "--list")
    {
        std::cout << "Connected cameras: " << devices.size() << '\n';
        for (const auto& device : devices)
            std::cout << "serial=" << device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER)
                      << "  name=" << device.get_info(RS2_CAMERA_INFO_NAME) << '\n';
        std::cout << usage;
        return 0;
    }
    if (argc < 3 || argc > 5)
        throw std::invalid_argument(usage);
    const std::string serial = argv[1];
    const std::string sensor_name = argv[2];
    if (sensor_name != "color" && sensor_name != "depth")
        throw std::invalid_argument("Sensor must be color or depth");
    const auto stream = sensor_name == "color" ? RS2_STREAM_COLOR : RS2_STREAM_DEPTH;
    rs2::device selected_device;
    for (const auto& device : devices)
        if (serial == device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER))
            selected_device = device;
    if (!selected_device)
        throw std::runtime_error("Camera not found; use rs_send --list to get its serial");
    rs2::sensor selected_sensor;
    for (const auto& sensor : selected_device.query_sensors())
        for (const auto& profile : sensor.get_stream_profiles())
            if (profile.stream_type() == stream)
            {
                selected_sensor = sensor;
                break;
            }
    if (!selected_sensor)
        throw std::runtime_error("Requested sensor was not found");
    std::cout << "librealsense SDK control options\n"
              << "serial=" << serial << "  sensor="
              << selected_sensor.get_info(RS2_CAMERA_INFO_NAME) << '\n';
    if (argc == 3)
    {
        for (const auto& [name, id] : options)
            if (selected_sensor.supports(id))
                describe_option(selected_sensor, name, id);
        return 0;
    }
    const auto found = options.find(argv[3]);
    if (found == options.end())
        throw std::invalid_argument("Unknown option; run rs_send SERIAL color|depth to list options");
    const auto id = found->second;
    describe_option(selected_sensor, argv[3], id);
    if (argc == 5)
    {
        const float requested = std::stof(argv[4]);
        std::cout << "TX SDK call: set_option(" << rs2_option_to_string(id)
                  << ", " << requested << ")\n";
        selected_sensor.set_option(id, requested);
        const auto readback = selected_sensor.get_option(id);
        std::cout << "RX readback: get_option(" << rs2_option_to_string(id)
                  << ")=" << readback << '\n';
    }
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
