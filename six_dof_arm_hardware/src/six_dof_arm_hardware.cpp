#include "six_dof_arm_hardware/six_dof_arm_hardware.hpp"
#include "rclcpp/rclcpp.hpp"
#include "pluginlib/class_list_macros.hpp"

#include <chrono>
#include <thread>
#include <algorithm>
#include <cerrno>

namespace six_dof_arm_hardware
{
    // No valid packet for this long -> report a hardware error (Teensy faulted, unplugged, or stalled)
    constexpr auto PACKET_TIMEOUT = std::chrono::milliseconds(1000);

    // The Teensy only starts sending once homing has finished, so activation must wait
    // at least as long as homing can take (6 joints, each seek + back-off).
    constexpr auto SYNC_TIMEOUT = std::chrono::seconds(180);

    // Packet layout: [start][7 x float32][checksum]. Must equal the number of ros2_control joints.
    constexpr size_t NUM_CHANNELS = 7;
    hardware_interface::CallbackReturn SixDofArmHardware::on_init(
        const hardware_interface::HardwareComponentInterfaceParams & params)
    {
        if (hardware_interface::SystemInterface::on_init(params) !=
            hardware_interface::CallbackReturn::SUCCESS)
        {
            return hardware_interface::CallbackReturn::ERROR;
        }
        // The packet carries exactly NUM_CHANNELS values. More joints would write past the
        // end of the 30-byte buffer; fewer would send uninitialised bytes to the Teensy.
        if (info_.joints.size() != NUM_CHANNELS) {
            RCLCPP_ERROR(rclcpp::get_logger("SixDofArmHardware"),
                         "ros2_control has %zu joints but the Teensy packet carries %zu "
                         "(J1-J4, wrist pitch, wrist roll, gripper). Fix the joint list in the xacro.",
                         info_.joints.size(), NUM_CHANNELS);
            return hardware_interface::CallbackReturn::ERROR;
        }

        // rest stays the same — info_ still populated by base class
        hw_commands_positions_.resize(info_.joints.size(), 0.0);
        hw_states_positions_.resize(info_.joints.size(), 0.0);
        hw_states_velocities_.resize(info_.joints.size(), 0.0);
        teensy_connected = false; //used for testing: true will run using actual hardware. False uses virtual hardware

        // Serial port: from <param name="serial_port"> in the ros2_control xacro, else the Teensy default.
        // A Teensy enumerates as a USB CDC device, i.e. /dev/ttyACM*, not /dev/ttyUSB*.
        auto it = info_.hardware_parameters.find("serial_port");
        serial_port_name_ = (it != info_.hardware_parameters.end()) ? it->second : "/dev/ttyACM0";

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn SixDofArmHardware::on_activate(
        const rclcpp_lifecycle::State & )
    {
        rx_buffer_.clear();
        bad_packets_in_row_ = 0;
        // Mock hardware: start everything at 0.0
        for (size_t i = 0; i < hw_states_positions_.size(); i++)
        {
            hw_states_positions_[i] = 0.0;
            hw_states_velocities_[i] = 0.0;
            hw_commands_positions_[i] = 0.0;
        }

        if (teensy_connected)
        {
            //Setting up serial port. Using tutorial from mbedded ninja, use for reference
            // O_NOCTTY: don't let the serial device become this process's controlling terminal
            serial_port = open(serial_port_name_.c_str(), O_RDWR | O_NOCTTY);

            // Check for errors
            if (serial_port < 0) {
                RCLCPP_ERROR(rclcpp::get_logger("SixDofArmHardware"),
                             "Could not open %s: %s", serial_port_name_.c_str(), strerror(errno));
                return hardware_interface::CallbackReturn::ERROR;
            }
            RCLCPP_INFO(rclcpp::get_logger("SixDofArmHardware"), "Opened %s", serial_port_name_.c_str());

            struct termios tty;

            if(tcgetattr(serial_port, &tty) != 0) {
                printf("Error %i from tcgetattr: %s\n", errno, strerror(errno));
            }

            //Set Control Modes (c_cflags)
            tty.c_cflag &= ~PARENB; // Clear parity bit, disabling parity (most common)
            tty.c_cflag &= ~CSTOPB; // Clear stop field, only one stop bit used
            tty.c_cflag &= ~CSIZE; // Clear all the size bits
            tty.c_cflag |= CS8; // 8 bits per byte
            tty.c_cflag &= ~CRTSCTS; // Disable RTS/CTS hardware flow control !!Come back to this!!

            //Settings Local Modes (c_lflags)
            tty.c_lflag &= ~ICANON;
            tty.c_lflag &= ~ECHO; // Disable echo
            tty.c_lflag &= ~ECHOE; // Disable erasure
            tty.c_lflag &= ~ECHONL; // Disable new-line echo
            tty.c_lflag &= ~ISIG; // Disable interpretation of INTR, QUIT and SUSP

            //Settings Input Modes
            tty.c_iflag &= ~(IXON | IXOFF | IXANY); // Turn off s/w flow ctrl
            tty.c_iflag &= ~(IGNBRK|BRKINT|PARMRK|ISTRIP|INLCR|IGNCR|ICRNL); // Disable any special handling of received bytes

            //Settings Output Modes
            tty.c_oflag &= ~OPOST; // Prevent special interpretation of output bytes (e.g. newline chars)
            tty.c_oflag &= ~ONLCR; // Prevent conversion of newline to carriage return/line feed

            //VMIN and VTIME: fully non-blocking. read() returns immediately with whatever
            //bytes are waiting (possibly none), so the ros2_control loop can never hang here.
            tty.c_cc[VTIME] = 0;
            tty.c_cc[VMIN] = 0;

            //Baud Rate TODO Read further into for speciffic design choice
            cfsetispeed(&tty, B9600);
            cfsetospeed(&tty, B9600);

            //Saving Terminos
            if (tcsetattr(serial_port, TCSANOW, &tty) != 0) {
                printf("Error %i from tcsetattr: %s\n", errno, strerror(errno));
            }

            // Sync to the packet stream and keep the first valid packet:
            // after homing, this is the arm's resting (home) state.
            uint8_t home_packet[30];
            RCLCPP_INFO(rclcpp::get_logger("SixDofArmHardware"),
                        "Waiting for Teensy to finish homing (up to %ld s)...", (long)SYNC_TIMEOUT.count());
            if (!sync_packet(home_packet)) {
                RCLCPP_ERROR(rclcpp::get_logger("SixDofArmHardware"), "Failed to sync with Teensy, aborting activation");
                return hardware_interface::CallbackReturn::ERROR;
            }

            // Start states AND commands from the real resting state, so the first
            // write() tells the Teensy to hold where it already is.
            for (size_t i = 0; i < info_.joints.size(); i++)
            {
                float position;
                memcpy(&position, &home_packet[1 + i*4], 4);
                hw_states_positions_[i]   = position;
                hw_commands_positions_[i] = position;
            }

            last_packet_time_ = std::chrono::steady_clock::now();
            RCLCPP_INFO(rclcpp::get_logger("SixDofArmHardware"), "Initial state taken from Teensy home position");
        }

        return hardware_interface::CallbackReturn::SUCCESS;
    }

     hardware_interface::CallbackReturn SixDofArmHardware::on_deactivate(
      const rclcpp_lifecycle::State & )
    {
        if (teensy_connected){
            close(serial_port);
        }
     return hardware_interface::CallbackReturn::SUCCESS;
    }


    std::vector<hardware_interface::StateInterface>
    SixDofArmHardware::export_state_interfaces()
    {
        std::vector<hardware_interface::StateInterface> state_interfaces;

        for (size_t i = 0; i < info_.joints.size(); i++)
        {
            // Register this joint's POSITION state
            state_interfaces.emplace_back(
                hardware_interface::StateInterface(
                    info_.joints[i].name,                    // joint name
                    hardware_interface::HW_IF_POSITION,      // "position"
                    &hw_states_positions_[i]));               // pointer to the data

            // Register this joint's VELOCITY state
            state_interfaces.emplace_back(
                hardware_interface::StateInterface(
                    info_.joints[i].name,
                    hardware_interface::HW_IF_VELOCITY,
                    &hw_states_velocities_[i]));
        }

        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface>
    SixDofArmHardware::export_command_interfaces()
    {
        std::vector<hardware_interface::CommandInterface> command_interfaces;

        for (size_t i = 0; i < info_.joints.size(); i++)
        {
            command_interfaces.emplace_back(
                hardware_interface::CommandInterface(
                    info_.joints[i].name,
                    hardware_interface::HW_IF_POSITION,
                    &hw_commands_positions_[i]));    // ← command vector, not state
        }

        return command_interfaces;
    }

    hardware_interface::return_type
    SixDofArmHardware::read(const rclcpp::Time &, const rclcpp::Duration & ) //reading joint angles from teensy
    {
        if (!teensy_connected) {
            return hardware_interface::return_type::OK;
        }

        // 1. Drain everything waiting on the port into rx_buffer_ (non-blocking).
        //    Reading it all each cycle means old packets can never pile up.
        uint8_t chunk[256];
        while (true) {
            int n = ::read(serial_port, chunk, sizeof(chunk));
            if (n > 0) {
                rx_buffer_.insert(rx_buffer_.end(), chunk, chunk + n);
            } else if (n == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
                break;                                   // nothing more waiting
            } else {                                     // real error, e.g. the USB cable was pulled
                RCLCPP_ERROR(rclcpp::get_logger("SixDofArmHardware"),
                             "Serial read failed: %s", strerror(errno));
                return hardware_interface::return_type::ERROR;
            }
        }

        // 2. Scan for packets. A candidate starts at a START_BYTE and is valid only if its
        //    checksum matches. On a failed candidate, drop ONE byte and scan again: after a
        //    lost byte, several candidates fail in a row until the scan lands on a real
        //    start byte, and from there the stream is aligned again.
        bool got_packet = false;
        uint8_t latest[30];
        size_t pos = 0;
        size_t bytes_skipped = 0;

        while (rx_buffer_.size() - pos >= 30) {
            if (rx_buffer_[pos] != START_BYTE) {        // not a packet start: skip it
                pos++;
                bytes_skipped++;
                continue;
            }

            uint8_t candidate[30];
            std::copy(rx_buffer_.begin() + pos, rx_buffer_.begin() + pos + 30, candidate);

            if (candidate[29] == checksum(candidate)) { // valid: keep it, jump a whole packet
                memcpy(latest, candidate, 30);
                got_packet = true;
                pos += 30;
            } else {                                    // false start or corrupted: shift by one
                bad_packets_in_row_++;
                pos++;
                bytes_skipped++;
            }
        }
        // Keep only the unscanned tail (a partial packet still arriving)
        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + pos);

        // 3. Report realignment once it has happened
        if (got_packet && bad_packets_in_row_ > 0) {
            RCLCPP_WARN(rclcpp::get_logger("SixDofArmHardware"),
                        "Serial stream realigned: %d bad candidate(s), %zu byte(s) skipped",
                        bad_packets_in_row_, bytes_skipped);
            bad_packets_in_row_ = 0;
        }

        // 4. Use only the NEWEST valid packet this cycle
        if (got_packet) {
            for (size_t i = 0; i < info_.joints.size(); i++)
            {
                float position;
                memcpy(&position, &latest[1 + i*4], 4);
                hw_states_positions_[i] = position;
            }
            last_packet_time_ = std::chrono::steady_clock::now();   // valid packet: reset the watchdog
        }

        // 5. Error catch: no valid packet for too long -> the Teensy has faulted, stalled,
        //    or the stream can't realign. Returning ERROR makes ros2_control stop this hardware.
        if (std::chrono::steady_clock::now() - last_packet_time_ > PACKET_TIMEOUT) {
            RCLCPP_ERROR(rclcpp::get_logger("SixDofArmHardware"),
                         "No valid packet from Teensy for %ld ms: Teensy faulted or disconnected",
                         (long)PACKET_TIMEOUT.count());
            return hardware_interface::return_type::ERROR;
        }

        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type
    SixDofArmHardware::write(const rclcpp::Time &, const rclcpp::Duration & ) //writing joint angles to teensy
    {
        if (!teensy_connected) {
            return hardware_interface::return_type::OK;
        }

        if (teensy_connected){

            uint8_t buffer[30];
            buffer[0] = START_BYTE;
            for (size_t i = 0; i<info_.joints.size(); i++)
            {
                float position;
                position = hw_commands_positions_[i];
                memcpy(&buffer[1+i*4], &position, 4);
            }

            buffer[29] = checksum(buffer);
            if (::write(serial_port, buffer, 30) < 0) {   // write error, e.g. the USB cable was pulled
                RCLCPP_ERROR(rclcpp::get_logger("SixDofArmHardware"),
                             "Serial write failed: %s", strerror(errno));
                return hardware_interface::return_type::ERROR;
            }
        }
        return hardware_interface::return_type::OK;

    }

    uint8_t SixDofArmHardware::checksum(uint8_t buffer[30])
    {
        uint8_t checksum_value = 0;
        for (size_t i = 0; i < 29; i++) {
            checksum_value += buffer[i];
        }
        return checksum_value;
    }

    // Finds the start byte, reads one full packet, checks it, and copies it into out_packet.
    bool SixDofArmHardware::sync_packet(uint8_t out_packet[30]){

        uint8_t start_byte_check = 0x00;

        auto start_time = std::chrono::steady_clock::now();
        auto timed_out = [&]() {
            return std::chrono::steady_clock::now() - start_time > SYNC_TIMEOUT;
        };

        // The port is non-blocking now, so read() may return 0 bytes: keep trying until the timeout
        while(start_byte_check != START_BYTE)
        {
            if (::read(serial_port, &start_byte_check, 1) != 1) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));   // don't spin the CPU
            }
            if (timed_out())
            {
                RCLCPP_ERROR(rclcpp::get_logger("SixDofArmHardware"),
                             "Sync timeout after %ld s: no packets from Teensy (homing failed or not powered?)",
                             (long)SYNC_TIMEOUT.count());
                return false;
            }
        }

        uint8_t buffer[30];
        memcpy(&buffer[0], &start_byte_check, 1);      // copy start byte into position 0

        // Collect the remaining 29 bytes; they may arrive across several reads
        int got = 0;
        while (got < 29)
        {
            int n = ::read(serial_port, &buffer[1 + got], 29 - got);
            if (n > 0) {
                got += n;
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            if (timed_out()) {
                RCLCPP_WARN(rclcpp::get_logger("SixDofArmHardware"), "Incomplete packet, discarding");
                return false;
            }
        }

        if (buffer[29] != checksum(buffer)) { //check the checksum byte
            RCLCPP_WARN(rclcpp::get_logger("SixDofArmHardware"), "Bad checksum, discarding packet");
            return false;
        }

        memcpy(out_packet, buffer, 30);                // hand the valid packet back to the caller

        RCLCPP_INFO(rclcpp::get_logger("SixDofArmHardware"), "Synced to Teensy packet stream!");
        return true;
    }

}

PLUGINLIB_EXPORT_CLASS(
    six_dof_arm_hardware::SixDofArmHardware,
    hardware_interface::SystemInterface)
