#include "uwb_follower_localization/serial_line_reader.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace uwb_follower_localization
{

SerialLineReader::SerialLineReader(
  const std::string & port_name,
  int baud_rate,
  const rclcpp::Logger & logger)
: port_name_(port_name),
  baud_rate_(baud_rate),
  file_descriptor_(-1),
  logger_(logger)
{
}

SerialLineReader::~SerialLineReader()
{
  closePort();
}

bool SerialLineReader::openPort(std::string & error_message)
{
  if (isOpen()) {
    return true;
  }

  file_descriptor_ = ::open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (file_descriptor_ < 0) {
    error_message = "open(" + port_name_ + ") failed: " + std::strerror(errno);
    return false;
  }

  termios config {};
  if (::tcgetattr(file_descriptor_, &config) != 0) {
    error_message = "tcgetattr(" + port_name_ + ") failed: " + std::strerror(errno);
    closePort();
    return false;
  }

  const int baud_constant = getBaudConstant(baud_rate_);
  ::cfmakeraw(&config);
  ::cfsetispeed(&config, static_cast<speed_t>(baud_constant));
  ::cfsetospeed(&config, static_cast<speed_t>(baud_constant));

  config.c_cflag |= (CLOCAL | CREAD);
  config.c_cflag &= ~CSTOPB;
  config.c_cflag &= ~PARENB;
  config.c_cflag &= ~CRTSCTS;
  config.c_cflag &= ~CSIZE;
  config.c_cflag |= CS8;
  config.c_cc[VMIN] = 0;
  config.c_cc[VTIME] = 0;

  if (::tcsetattr(file_descriptor_, TCSANOW, &config) != 0) {
    error_message = "tcsetattr(" + port_name_ + ") failed: " + std::strerror(errno);
    closePort();
    return false;
  }

  ::tcflush(file_descriptor_, TCIOFLUSH);
  RCLCPP_INFO(logger_, "Opened UWB serial port %s @ %d baud", port_name_.c_str(), baud_rate_);
  return true;
}

void SerialLineReader::closePort()
{
  if (file_descriptor_ >= 0) {
    ::close(file_descriptor_);
    file_descriptor_ = -1;
  }
}

bool SerialLineReader::isOpen() const
{
  return file_descriptor_ >= 0;
}

std::vector<std::string> SerialLineReader::readAvailableLines()
{
  std::vector<std::string> lines;
  if (!isOpen()) {
    return lines;
  }

  char chunk[256];
  while (true) {
    const ssize_t bytes_read = ::read(file_descriptor_, chunk, sizeof(chunk));
    if (bytes_read > 0) {
      buffer_.append(chunk, static_cast<std::size_t>(bytes_read));
      continue;
    }

    if (bytes_read == 0) {
      break;
    }

    if (errno == EAGAIN || errno == EWOULDBLOCK) {
      break;
    }

    RCLCPP_WARN(logger_, "Read error on %s: %s", port_name_.c_str(), std::strerror(errno));
    closePort();
    buffer_.clear();
    return lines;
  }

  std::size_t line_end = 0;
  while ((line_end = buffer_.find('\n')) != std::string::npos) {
    std::string line = buffer_.substr(0, line_end);
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    if (!line.empty()) {
      lines.push_back(line);
    }
    buffer_.erase(0, line_end + 1U);
  }

  if (buffer_.size() > 8192U) {
    RCLCPP_WARN(logger_, "Serial buffer on %s grew too large, clearing it", port_name_.c_str());
    buffer_.clear();
  }

  return lines;
}

int SerialLineReader::getBaudConstant(int baud_rate) const
{
  switch (baud_rate) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 921600:
      return B921600;
    default:
      RCLCPP_WARN(
        logger_,
        "Unsupported baud rate %d on %s, falling back to 115200",
        baud_rate_,
        port_name_.c_str());
      return B115200;
  }
}

}  // namespace uwb_follower_localization
