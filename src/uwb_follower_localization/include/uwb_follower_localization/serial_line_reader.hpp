#ifndef UWB_FOLLOWER_LOCALIZATION__SERIAL_LINE_READER_HPP_
#define UWB_FOLLOWER_LOCALIZATION__SERIAL_LINE_READER_HPP_

#include <rclcpp/rclcpp.hpp>

#include <string>
#include <vector>

namespace uwb_follower_localization
{

class SerialLineReader
{
public:
  SerialLineReader(const std::string & port_name, int baud_rate, const rclcpp::Logger & logger);
  ~SerialLineReader();

  SerialLineReader(const SerialLineReader &) = delete;
  SerialLineReader & operator=(const SerialLineReader &) = delete;

  bool openPort(std::string & error_message);
  void closePort();
  bool isOpen() const;
  std::vector<std::string> readAvailableLines();

private:
  int getBaudConstant(int baud_rate) const;

  std::string port_name_;
  int baud_rate_;
  int file_descriptor_;
  std::string buffer_;
  rclcpp::Logger logger_;
};

}  // namespace uwb_follower_localization

#endif  // UWB_FOLLOWER_LOCALIZATION__SERIAL_LINE_READER_HPP_
