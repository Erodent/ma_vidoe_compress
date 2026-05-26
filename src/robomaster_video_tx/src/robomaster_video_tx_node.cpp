// c:\Users\Realnt\Desktop\hero_vt\Pacific_doorlock_sniper\src\robomaster_video_tx\src\robomaster_video_tx_node.cpp
#include "robomaster_video_tx/robomaster_video_tx_node.hpp"
#include <cstring>
#include <algorithm>

namespace robomaster_video_tx
{

RoboMasterVideoTxNode::RoboMasterVideoTxNode(const rclcpp::NodeOptions & options)
: Node("robomaster_video_tx_node", options),
  io_context_(),
  serial_port_(nullptr),
  running_(false),
  packet_seq_(0),
  frame_id_(0),
  total_packets_sent_(0),
  total_bytes_sent_(0),
  last_telemetry_ns_(0)
{
  param_serial_port_ = this->declare_parameter("serial_port", "/dev/ttyUSB0");
  param_baud_rate_ = this->declare_parameter("baud_rate", 921600);
  param_send_rate_hz_ = this->declare_parameter("send_rate_hz", 50);
  param_queue_size_ = this->declare_parameter("queue_size", 100);
  param_enable_debug_ = this->declare_parameter("enable_debug", false);

  if (param_send_rate_hz_ <= 0) {
    RCLCPP_WARN(this->get_logger(), "Invalid send_rate_hz=%d, clamp to 1", param_send_rate_hz_);
    param_send_rate_hz_ = 1;
  }
  if (param_send_rate_hz_ > 50) {
    RCLCPP_WARN(this->get_logger(), "send_rate_hz=%d too high, clamp to 50", param_send_rate_hz_);
    param_send_rate_hz_ = 50;
  }

  if (param_queue_size_ < 10) {
    RCLCPP_WARN(this->get_logger(), "queue_size=%d too low, clamp to 10", param_queue_size_);
    param_queue_size_ = 10;
  }

  try {
    serial_port_ = std::make_unique<boost::asio::serial_port>(io_context_, param_serial_port_);
    serial_port_->set_option(boost::asio::serial_port_base::baud_rate(param_baud_rate_));
    serial_port_->set_option(boost::asio::serial_port_base::character_size(8));
    serial_port_->set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
    serial_port_->set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
    serial_port_->set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));
    
    RCLCPP_INFO(this->get_logger(), "Serial port opened: %s @ %d baud", 
                param_serial_port_.c_str(), param_baud_rate_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open serial port: %s", e.what());
    throw;
  }

  video_sub_ = this->create_subscription<doorlock_sniper::msg::VideoPacket>(
    "video_stream",
    rclcpp::QoS(rclcpp::KeepLast(100)).reliable(),
    std::bind(&RoboMasterVideoTxNode::video_packet_callback, this, std::placeholders::_1));

  running_ = true;
  send_thread_ = std::thread(&RoboMasterVideoTxNode::send_thread, this);

  RCLCPP_INFO(this->get_logger(), 
              "RoboMasterVideoTxNode initialized: port=%s, baud=%d, rate=%dHz, queue=%d",
              param_serial_port_.c_str(), param_baud_rate_, param_send_rate_hz_, param_queue_size_);
}

RoboMasterVideoTxNode::~RoboMasterVideoTxNode()
{
  running_ = false;
  if (send_thread_.joinable()) {
    send_thread_.join();
  }
  
  if (serial_port_ && serial_port_->is_open()) {
    serial_port_->close();
  }
  
  RCLCPP_INFO(this->get_logger(), "RoboMasterVideoTxNode shutdown: sent %u packets, %u bytes", 
              total_packets_sent_, total_bytes_sent_);
}

void RoboMasterVideoTxNode::video_packet_callback(const doorlock_sniper::msg::VideoPacket::SharedPtr msg)
{
  std::vector<uint8_t> data;
  data.reserve(sizeof(msg->sequence_id) + sizeof(msg->timestamp_ns) + msg->data.size());
  
  uint64_t seq = msg->sequence_id;
  uint64_t timestamp = msg->timestamp_ns;
  
  data.insert(data.end(), reinterpret_cast<uint8_t*>(&seq), 
              reinterpret_cast<uint8_t*>(&seq) + sizeof(seq));
  data.insert(data.end(), reinterpret_cast<uint8_t*>(&timestamp), 
              reinterpret_cast<uint8_t*>(&timestamp) + sizeof(timestamp));
  data.insert(data.end(), msg->data.begin(), msg->data.end());
  
  process_video_data(data);
}

void RoboMasterVideoTxNode::process_video_data(const std::vector<uint8_t>& data)
{
  if (data.empty()) return;
  
  const uint16_t total_chunks = (data.size() + MAX_CHUNK_DATA_SIZE - 1) / MAX_CHUNK_DATA_SIZE;
  const uint32_t timestamp_ms = static_cast<uint32_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
  
  for (uint16_t chunk_idx = 0; chunk_idx < total_chunks; ++chunk_idx) {
    const size_t offset = chunk_idx * MAX_CHUNK_DATA_SIZE;
    const size_t chunk_size = std::min(MAX_CHUNK_DATA_SIZE, data.size() - offset);
    
    std::vector<uint8_t> frame;
    frame.reserve(5 + 2 + CUSTOM_HEADER_SIZE + chunk_size + 2);
    
    frame.push_back(SOF_BYTE);
    
    uint16_t data_length = 2 + CUSTOM_HEADER_SIZE + chunk_size;
    frame.push_back(data_length & 0xFF);
    frame.push_back((data_length >> 8) & 0xFF);
    
    frame.push_back(packet_seq_);
    packet_seq_ = (packet_seq_ + 1) % 256;
    
    uint8_t crc8 = calc_crc8(frame.data(), 4);
    frame.push_back(crc8);
    
    frame.push_back(CMD_ID_CUSTOM_DATA & 0xFF);
    frame.push_back((CMD_ID_CUSTOM_DATA >> 8) & 0xFF);
    
    CustomHeader header;
    header.frame_id = frame_id_;
    header.total_chunks = total_chunks;
    header.chunk_index = chunk_idx;
    header.timestamp = timestamp_ms;
    std::memset(header.reserved, 0, sizeof(header.reserved));
    
    build_custom_header(frame.data() + frame.size(), header);
    frame.insert(frame.end(), reinterpret_cast<uint8_t*>(&header), 
                reinterpret_cast<uint8_t*>(&header) + CUSTOM_HEADER_SIZE);
    
    frame.insert(frame.end(), data.begin() + offset, data.begin() + offset + chunk_size);
    
    uint16_t crc16 = calc_crc16(frame.data(), frame.size());
    frame.push_back(crc16 & 0xFF);
    frame.push_back((crc16 >> 8) & 0xFF);
    
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (send_queue_.size() >= static_cast<size_t>(param_queue_size_)) {
      send_queue_.pop_front();
    }
    send_queue_.push_back(frame);
  }
  
  frame_id_++;
}

void RoboMasterVideoTxNode::send_thread()
{
  const auto interval = std::chrono::milliseconds(1000 / param_send_rate_hz_);
  
  while (running_) {
    auto start_time = std::chrono::steady_clock::now();
    
    std::vector<uint8_t> frame_to_send;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (!send_queue_.empty()) {
        frame_to_send = send_queue_.front();
        send_queue_.pop_front();
      }
    }
    
    if (!frame_to_send.empty() && serial_port_ && serial_port_->is_open()) {
      try {
        boost::asio::write(*serial_port_, boost::asio::buffer(frame_to_send));
        total_packets_sent_++;
        total_bytes_sent_ += frame_to_send.size();
        
        if (param_enable_debug_) {
          RCLCPP_DEBUG(this->get_logger(), "Sent frame: %zu bytes", frame_to_send.size());
        }
      } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "Serial write error: %s", e.what());
      }
    }
    
    auto end_time = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
    if (elapsed < interval) {
      std::this_thread::sleep_for(interval - elapsed);
    }
    
    const int64_t now_ns = this->now().nanoseconds();
    if (now_ns - last_telemetry_ns_ > 2000000000LL) {
      RCLCPP_INFO(this->get_logger(), 
                  "Telemetry: sent %u packets, %u bytes, queue size: %zu",
                  total_packets_sent_, total_bytes_sent_, send_queue_.size());
      last_telemetry_ns_ = now_ns;
    }
  }
}

void RoboMasterVideoTxNode::send_frame(const std::vector<uint8_t>& frame)
{
  if (serial_port_ && serial_port_->is_open()) {
    try {
      boost::asio::write(*serial_port_, boost::asio::buffer(frame));
      total_packets_sent_++;
      total_bytes_sent_ += frame.size();
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Serial write error: %s", e.what());
    }
  }
}

uint8_t RoboMasterVideoTxNode::calc_crc8(const uint8_t* data, uint16_t len)
{
  uint8_t crc = 0xFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t j = 0; j < 8; j++) {
      crc = (crc & 0x80) ? ((crc << 1) ^ 0x31) : (crc << 1);
    }
  }
  return crc;
}

uint16_t RoboMasterVideoTxNode::calc_crc16(const uint8_t* data, uint16_t len)
{
  uint16_t crc = 0xFFFF;
  for (uint16_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t j = 0; j < 8; j++) {
      crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
    }
  }
  return crc;
}

void RoboMasterVideoTxNode::build_custom_header(uint8_t* buffer, const CustomHeader& header)
{
  buffer[0] = header.frame_id & 0xFF;
  buffer[1] = (header.frame_id >> 8) & 0xFF;
  buffer[2] = header.total_chunks & 0xFF;
  buffer[3] = (header.total_chunks >> 8) & 0xFF;
  buffer[4] = header.chunk_index & 0xFF;
  buffer[5] = (header.chunk_index >> 8) & 0xFF;
  buffer[6] = header.timestamp & 0xFF;
  buffer[7] = (header.timestamp >> 8) & 0xFF;
  buffer[8] = (header.timestamp >> 16) & 0xFF;
  buffer[9] = (header.timestamp >> 24) & 0xFF;
  std::memset(buffer + 10, 0, 6);
}

} // namespace robomaster_video_tx

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(robomaster_video_tx::RoboMasterVideoTxNode)