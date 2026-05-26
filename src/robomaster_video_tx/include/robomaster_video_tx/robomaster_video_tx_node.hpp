// c:\Users\Realnt\Desktop\hero_vt\Pacific_doorlock_sniper\src\robomaster_video_tx\include\robomaster_video_tx\robomaster_video_tx_node.hpp
#ifndef ROBOMASTER_VIDEO_TX_ROBOMASTER_VIDEO_TX_NODE_HPP_
#define ROBOMASTER_VIDEO_TX_ROBOMASTER_VIDEO_TX_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <doorlock_sniper/msg/video_packet.hpp>
#include <boost/asio.hpp>
#include <boost/asio/serial_port.hpp>
#include <vector>
#include <deque>
#include <mutex>
#include <atomic>
#include <thread>
#include <chrono>

namespace robomaster_video_tx
{

constexpr uint16_t CMD_ID_CUSTOM_DATA = 0x0310;
constexpr uint16_t MAX_DATA_LENGTH = 300;
constexpr uint16_t CUSTOM_HEADER_SIZE = 16;
constexpr uint16_t MAX_CHUNK_DATA_SIZE = MAX_DATA_LENGTH - CUSTOM_HEADER_SIZE;
constexpr uint8_t SOF_BYTE = 0xA5;

struct CustomHeader
{
  uint16_t frame_id;
  uint16_t total_chunks;
  uint16_t chunk_index;
  uint32_t timestamp;
  uint8_t reserved[6];
};

class RoboMasterVideoTxNode : public rclcpp::Node
{
public:
  explicit RoboMasterVideoTxNode(const rclcpp::NodeOptions & options);
  ~RoboMasterVideoTxNode() override;

private:
  void video_packet_callback(const doorlock_sniper::msg::VideoPacket::SharedPtr msg);
  void send_thread();
  void process_video_data(const std::vector<uint8_t>& data);
  void send_frame(const std::vector<uint8_t>& frame);
  
  uint8_t calc_crc8(const uint8_t* data, uint16_t len);
  uint16_t calc_crc16(const uint8_t* data, uint16_t len);
  void build_custom_header(uint8_t* buffer, const CustomHeader& header);
  
  boost::asio::io_context io_context_;
  std::unique_ptr<boost::asio::serial_port> serial_port_;
  
  rclcpp::Subscription<doorlock_sniper::msg::VideoPacket>::SharedPtr video_sub_;
  
  std::thread send_thread_;
  std::atomic<bool> running_;
  
  std::deque<std::vector<uint8_t>> send_queue_;
  std::mutex queue_mutex_;
  
  uint8_t packet_seq_;
  uint16_t frame_id_;
  uint32_t total_packets_sent_;
  uint32_t total_bytes_sent_;
  
  std::string param_serial_port_;
  int param_baud_rate_;
  int param_send_rate_hz_;
  int param_queue_size_;
  bool param_enable_debug_;
  
  int64_t last_telemetry_ns_;
};

} // namespace robomaster_video_tx

#endif