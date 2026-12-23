#include "rclcpp/rclcpp.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fmt/format.h>

#ifdef ZEBRA_ZERO_BUILD_REAL_HARDWARE
#include "real-hardware.h"
#endif
#include "mock-hardware.h"
#include "hardware.h"
#include "servo.h"

namespace zebra_zero
{
    int velocity_list[] = {
        100000,
        100000,
        100000,
        100000,
        200000,
        100000,
    };

    int acceleration_list[] = {
        10000,
        10000,
        10000,
        10000,
        20000,
        10000,
    };

    RobotSystem::~RobotSystem()
    {
        cleanup_bus();
    }

    CallbackReturn RobotSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams &params)
    {
        if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS)
        {
            return CallbackReturn::ERROR;
        }
        if (info_.joints.size() != 6)
        {
            RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "Expected exactly six joints");
            return CallbackReturn::ERROR;
        }
        // TODO: This is hacky, find a better way to get this information in from a launch file
        const char* mock = std::getenv("MOCK_ZEBRA_ZERO");
        if (mock && strcmp(mock, "true") == 0)
        {
            zebra_zero::HardwareAbstractionLayer::set_instance(new zebra_zero::MockHardwareAbstractionLayer());
        }
        else
        {
#ifdef ZEBRA_ZERO_BUILD_REAL_HARDWARE
            zebra_zero::HardwareAbstractionLayer::set_instance(new zebra_zero::RealHardwareAbstractionLayer());
#else
            RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"),
                         "Serial hardware support is disabled. Use mock_components or set "
                         "MOCK_ZEBRA_ZERO=true, or rebuild with ZEBRA_ZERO_BUILD_REAL_HARDWARE=ON");
            return CallbackReturn::ERROR;
#endif
        }
        modules_ = 0;
        position_active_ = false;
        velocity_active_ = false;
        effort_active_ = false;

        home_position_.assign(6, 0);
        home_position_[1] = M_PI / 2;
        home_position_[2] = -M_PI / 2;
        home_position_[4] = -M_PI / 2;

        minimum_values_.assign(6, 0);
        maximum_values_.assign(6, 0);

        int joint_ix = 0;
        for (const auto &joint : info_.joints)
        {
            for (const auto *name : {"position", "velocity"})
            {
                const auto has_interface = [name](const auto &interface) { return interface.name == name; };
                if (std::none_of(joint.state_interfaces.begin(), joint.state_interfaces.end(), has_interface))
                {
                    RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"),
                                 "Joint %s is missing state interface %s", joint.name.c_str(), name);
                    return CallbackReturn::ERROR;
                }
            }
            for (const auto *name : {"position", "velocity", "effort"})
            {
                const auto has_interface = [name](const auto &interface) { return interface.name == name; };
                if (std::none_of(joint.command_interfaces.begin(), joint.command_interfaces.end(), has_interface))
                {
                    RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"),
                                 "Joint %s is missing command interface %s", joint.name.c_str(), name);
                    return CallbackReturn::ERROR;
                }
            }
            for (const auto &interface : joint.command_interfaces)
            {
                if (interface.name == "position")
                {
                    if (interface.min.size() > 0)
                    {
                        minimum_values_[joint_ix] = std::stof(interface.min);
                    }
                    if (interface.max.size() > 0)
                    {
                        maximum_values_[joint_ix] = std::stof(interface.max);
                    }
                }

            }
            joint_ix++;
        }

        return CallbackReturn::SUCCESS;
    }

    CallbackReturn RobotSystem::on_configure(const rclcpp_lifecycle::State &previous_state)
    {
        const auto result = hardware_interface::SystemInterface::on_configure(previous_state);
        if (result != CallbackReturn::SUCCESS)
        {
            return result;
        }
        if (nmc != nullptr)
        {
            RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "NMC bus is already configured");
            return CallbackReturn::ERROR;
        }

        const auto serial_device = info_.hardware_parameters.find("serial_device");
        const std::string device_path = serial_device == info_.hardware_parameters.end()
            ? "/dev/ttyARM" : serial_device->second;
        if (device_path.empty())
        {
            RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "Serial device path must not be empty.");
            return CallbackReturn::ERROR;
        }
        nmc = new NmcBus(device_path.c_str(), 115200);
        modules_ = static_cast<int>(nmc->init());
        if (modules_ == 0 || modules_ > 6 || nmc->modules().size() != static_cast<unsigned int>(modules_))
        {
            RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "Failed to initialize all detected NMC modules");
            cleanup_bus();
            return CallbackReturn::ERROR;
        }
        RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Found: %d modules", modules_);

        for (int i = 0; i < modules_; i++)
        {
            Servo *servo = (Servo *)nmc->module(i);
            if (!servo->zero())
            {
                RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "Failed to zero module %d", i);
                cleanup_bus();
                return CallbackReturn::ERROR;
            }
        }

        return CallbackReturn::SUCCESS;
    }

    CallbackReturn RobotSystem::on_activate(const rclcpp_lifecycle::State &previous_state)
    {
        if (hardware_interface::SystemInterface::on_activate(previous_state) != CallbackReturn::SUCCESS)
        {
            return CallbackReturn::ERROR;
        }

        return CallbackReturn::SUCCESS;
    }

    CallbackReturn RobotSystem::on_deactivate(const rclcpp_lifecycle::State &previous_state)
    {
        const auto result = hardware_interface::SystemInterface::on_deactivate(previous_state);
        if (result != CallbackReturn::SUCCESS)
        {
            return result;
        }
        RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Deactivating!");

        position_active_ = false;
        velocity_active_ = false;
        effort_active_ = false;
        bool stopped = true;
        if (nmc != nullptr)
        {
            for (auto *module : nmc->modules())
            {
                if (module->type() == ModuleType::SERVO && !static_cast<Servo *>(module)->stop(false))
                {
                    stopped = false;
                    RCLCPP_ERROR(rclcpp::get_logger("ZebraZeroHardware"), "Failed to stop module %d during deactivation", module->index());
                }
            }
        }
        return stopped ? result : CallbackReturn::ERROR;
    }

    void RobotSystem::cleanup_bus()
    {
        if (nmc == nullptr)
        {
            return;
        }
        delete nmc;
        nmc = nullptr;
        modules_ = 0;
        position_active_ = false;
        velocity_active_ = false;
        effort_active_ = false;
    }

    CallbackReturn RobotSystem::on_cleanup(const rclcpp_lifecycle::State &previous_state)
    {
        const auto result = hardware_interface::SystemInterface::on_cleanup(previous_state);
        cleanup_bus();
        return result;
    }

    return_type RobotSystem::read(__attribute__((unused)) const rclcpp::Time &time, __attribute__((unused)) const rclcpp::Duration &period)
    {
        // TODO: move this into the constructor
        std::vector<int> encoders;
        std::vector<int> encoder_velocity;
        std::vector<double> zeros;
        encoders.assign(6, 0);
        encoder_velocity.assign(6, 0);
        zeros.assign(6, 0);

        for (int i = 0; i < modules_; i++)
        {
            int pos, vel;
            Servo *servo = (Servo *)nmc->module(i);
            servo->read(&pos, &vel);
            encoders[i] = pos;
            encoder_velocity[i] = vel;
        }
        RCLCPP_DEBUG(rclcpp::get_logger("ZebraZeroHardware"), "encoders: %d %d %d", encoders[3], encoders[4], encoders[5]);

        std::vector<double> position(6), velocity(6);
        RobotSystem::encoders_to_angles(encoders, position, home_position_);
        RobotSystem::encoders_to_angles(encoder_velocity, velocity, zeros);
        for (size_t i = 0; i < info_.joints.size(); ++i)
        {
            set_state(info_.joints[i].name + "/position", position[i]);
            set_state(info_.joints[i].name + "/velocity", velocity[i]);
        }

        return return_type::OK;
    }

    return_type RobotSystem::write(__attribute__((unused)) const rclcpp::Time &time, __attribute__((unused)) const rclcpp::Duration &period)
    {
        std::vector<double> position(6);
        for (size_t i = 0; i < info_.joints.size(); i++)
        {
            position[i] = get_state(info_.joints[i].name + "/position");
            if (position[i] < minimum_values_[i] || position[i] > maximum_values_[i]) {
                RCLCPP_ERROR_STREAM(rclcpp::get_logger("ZebraZeroHardware"),
                    "Hardware beyond limits: " << (i + 1) << " ( " << position[i] << ")");
                for (auto module : nmc->modules())
                {
                    static_cast<Servo*>(module)->deactivate();
                }
                return return_type::ERROR;
            }
        }
        bool moving = false;
        for (int i = 0; i < modules_; i++)
        {
            moving = static_cast<Servo *>(nmc->module(i))->moving() || moving;
        }
        if (moving)
        {
            for (int i = 0; i < modules_; i++)
            {
                static_cast<Servo *>(nmc->module(i))->noop();
            }
            return return_type::OK;
        }

        const char *mode = position_active_ ? "position" : velocity_active_ ? "velocity" : effort_active_ ? "effort" : nullptr;
        if (mode == nullptr)
        {
            if (nmc != nullptr)
            {
                for (int i = 0; i < modules_; i++)
                {
                    static_cast<Servo *>(nmc->module(i))->noop();
                }
            }
            return return_type::OK;
        }
        std::vector<double> command(6);
        for (size_t i = 0; i < info_.joints.size(); ++i)
        {
            command[i] = get_command(info_.joints[i].name + "/" + mode);
        }
        if (position_active_)
        {
            move_direct(command);
            // move_path(126, command, position);
        }
        else if (velocity_active_)
        {
            move_velocity(command);
        }
        else
        {
            move_effort(command);
        }

        return return_type::OK;
    }

    hardware_interface::CallbackReturn RobotSystem::on_shutdown(const rclcpp_lifecycle::State &previous_state)
    {
        RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Shutting down Zebra Zero");
        const auto result = hardware_interface::SystemInterface::on_shutdown(previous_state);
        if (result != CallbackReturn::SUCCESS)
        {
            return result;
        }
        cleanup_bus();
        return result;
    }

    void RobotSystem::encoders_to_angles(const std::vector<int> &encoders, std::vector<double> &angles, const std::vector<double> &home)
    {
        for (int i = 0; i < 3; i++)
        {
            angles[i] = (encoders[i] / 30557.75) + home[i];
        }
        double ec3 = encoders[3]; // * 17.33 / 24.0;
        double ec4 = encoders[4]; // * 17.33 / 24.0;
        double ec5 = encoders[5]; // * 17.33 / 24.0;

        angles[3] = ec3 / 11034.53 - encoders[2] / 20371.83 + home[3];
        angles[4] = ec5 / 22069.06 + ec4 / 44138.12 + encoders[2] / 27162.44 + home[4];
        angles[5] = ec5 / 11034.53 - ec4 / 22069.06 + ec3 / 11034.53 - encoders[2] / 40743.68 + home[5];

        // invert angles[0] because the motor is upside down
        angles[0] = -angles[0];
    }

    void RobotSystem::angles_to_encoders(const std::vector<double> &angles, std::vector<int> &encoders, const std::vector<double> &home)
    {
        for (int i = 0; i < 3; i++)
        {
            encoders[i] = (angles[i] - home[i]) * 30557.75;
        }

        double temp3 = 16551.79 * (angles[2] - home[2]);
        double temp4 = 11034.53 * (angles[3] - home[3]);

        encoders[3] = temp3 + temp4;
        encoders[4] = -temp3 + temp4 + 22069.06 * (angles[4] - home[4]) - 11034.53 * (angles[5] - home[5]);
        encoders[5] = -temp3 + 11034.53 * (angles[4] - home[4]) + 5517.265 * (home[3] - angles[3] + angles[5] - home[5]);
    
        // invert encoders[0] because the motor is upside down
        encoders[0] = -encoders[0];
    }

    void RobotSystem::move_effort(const std::vector<double> &command)
    {
        RCLCPP_DEBUG(rclcpp::get_logger("ZebraZeroHardware"),
                     "Setting joint effort to %g %g %g %g %g %g",
                     command[0], command[1], command[2], command[3], command[4], command[5]);

        for (int i = 0; i < modules_; i++)
        {
            // TODO: should compensate somewhat for elbow here. In practice it doesn't matter that much
            ((Servo *)nmc->module(i))->pwm(command[i]);
        }
    }

    void RobotSystem::move_velocity(const std::vector<double> &command)
    {
        std::vector<int> encoder;
        encoder.assign(6, 0);

        std::vector<double> zeros;
        zeros.assign(6, 0);

        RCLCPP_DEBUG(rclcpp::get_logger("ZebraZeroHardware"),
                     "Setting joint velocity to %g %g %g %g %g %g",
                     command[0], command[1], command[2], command[3], command[4], command[5]);

        RobotSystem::angles_to_encoders(command, encoder, zeros);
        RCLCPP_DEBUG(rclcpp::get_logger("ZebraZeroHardware"),
                     "Setting encoder velocity to %d %d %d %d %d %d", encoder[0], encoder[1], encoder[2], encoder[3], encoder[4], encoder[5]);

        for (int i = 0; i < modules_; i++)
        {
            ((Servo *)nmc->module(i))->velocity(encoder[i], encoder[i]);
        }
    }

    void RobotSystem::move_direct(const std::vector<double> &command)
    {
        std::vector<int> encoder;
        encoder.assign(6, 0);

        RobotSystem::angles_to_encoders(command, encoder, home_position_);

        for (int i = 0; i < modules_; i++)
        {
            ((Servo *)nmc->module(i))->write(encoder[i], velocity_list[i], acceleration_list[i]);
        }
    }

    void RobotSystem::move_path(int point_count, const std::vector<double> &command, const std::vector<double> &position)
    {
        if (nmc->moving())
        {
            RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Already moving.");
            return;
        }
        std::vector<int> encoder;
        encoder.assign(6, 0);

        std::vector<double> point;
        point.assign(6, 0);

        std::vector<long> paths[6];

        nmc->initPath();
        for (int joint = 0; joint < modules_; joint++)
        {
            paths[joint].assign(point_count, 0);
        }

        for (int p = 0; p < point_count; p++)
        {
            for (int joint = 0; joint < modules_; joint++)
            {
                double delta = command[joint] - position[joint];
                point[joint] = position[joint] + (delta * (p + 1)) / point_count;
            }
            RobotSystem::angles_to_encoders(point, encoder, home_position_);
            for (int joint = 0; joint < modules_; joint++)
            {
                paths[joint][p] = encoder[joint];
            }
        }

        for (int joint = 0; joint < modules_; joint++)
        {
            ((Servo *)nmc->module(joint))->setPath(paths[joint]);
        }
        nmc->startPath();
    }

    hardware_interface::return_type RobotSystem::prepare_command_mode_switch(
        const std::vector<std::string> &start_interfaces, const std::vector<std::string> &stop_interfaces)
    {
        // Taken from https://github.com/frankaemika/franka_ros2/blob/humble/franka_hardware/src/franka_hardware_interface.cpp
        auto contains_interface_type = [](const std::string &interface,
                                          const std::string &interface_type)
        {
            size_t slash_position = interface.find('/');
            if (slash_position != std::string::npos && slash_position + 1 < interface.size())
            {
                std::string after_slash = interface.substr(slash_position + 1);
                return after_slash == interface_type;
            }
            return false;
        };

        auto generate_error_message = [this](const std::string &start_stop_command,
                                             const std::string &interface_name,
                                             size_t actual_interface_size,
                                             size_t expected_interface_size)
        {
            std::string error_message =
                fmt::format("Invalid number of {} interfaces to {}. Expected {}, given {}", interface_name,
                            start_stop_command, expected_interface_size, actual_interface_size);
            RCLCPP_FATAL(rclcpp::get_logger("ZebraZeroHardware"), "%s", error_message.c_str());

            throw std::invalid_argument(error_message);
        };

        for (const auto &interface_type : {"position", "velocity", "effort"})
        {
            size_t num_stop_interface =
                std::count_if(stop_interfaces.begin(), stop_interfaces.end(),
                              [contains_interface_type, &interface_type](const std::string &interface_given)
                              {
                                  return contains_interface_type(interface_given, interface_type);
                              });
            size_t num_start_interface =
                std::count_if(start_interfaces.begin(), start_interfaces.end(),
                              [contains_interface_type, &interface_type](const std::string &interface_given)
                              {
                                  return contains_interface_type(interface_given, interface_type);
                              });

            if (num_stop_interface == 6)
            {
                stop_mode_ = interface_type;
            }
            else if (num_stop_interface != 0U)
            {
                generate_error_message("stop", interface_type, num_stop_interface, 6);
            }
            if (num_start_interface == 6)
            {
                start_mode_ = interface_type;
            }
            else if (num_start_interface != 0U)
            {
                generate_error_message("start", interface_type, num_start_interface, 6);
            }
        }

        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type RobotSystem::perform_command_mode_switch(
        __attribute__((unused)) const std::vector<std::string> &start_interfaces,
        __attribute__((unused)) const std::vector<std::string> &stop_interfaces)
    {
        if (start_mode_ == "position")
        {
            for (const auto &joint : info_.joints)
            {
                const auto name = joint.name + "/position";
                set_command(name, get_state(name));
            }
            position_active_ = true;
            effort_active_ = velocity_active_ = false;
            RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Position mode activated.");
        }
        else if (start_mode_ == "velocity")
        {
            for (const auto &joint : info_.joints)
            {
                set_command(joint.name + "/velocity", 0.0);
            }
            effort_active_ = position_active_ = false;
            velocity_active_ = true;
            RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Velocity mode activated.");
        }
        else if (start_mode_ == "effort")
        {
            for (const auto &joint : info_.joints)
            {
                set_command(joint.name + "/effort", 0.0);
            }
            effort_active_ = true;
            position_active_ = velocity_active_ = false;
            RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Effort mode activated.");
        }
        if (stop_mode_ == "position")
        {
            position_active_ = false;
            // TODO: actually stop robot here.
            RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Position mode deactivated.");
        }
        else if (stop_mode_ == "velocity")
        {
            velocity_active_ = false;
            // TODO: actually stop robot here.
            RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Velocity mode deactivated.");
        }
        else if (stop_mode_ == "effort")
        {
            effort_active_ = false;
            // TODO: actually stop robot here.
            RCLCPP_INFO(rclcpp::get_logger("ZebraZeroHardware"), "Effort mode deactivated.");
        }

        // clear out mode switches
        start_mode_ = "";
        stop_mode_ = "";

        return hardware_interface::return_type::OK;
    }
}

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(zebra_zero::RobotSystem, hardware_interface::SystemInterface)
