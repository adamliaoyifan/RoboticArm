// Offline retention control against the installed native cache. Distinct
// timestamped messages share one immutable payload to bound fixture RAM.
// This exercises byte accounting, not DDS delivery or recorder throughput.
#include <rosbag2_cpp/cache/message_cache_circular_buffer.hpp>
#include <rcutils/allocator.h>
#include <rcutils/types/uint8_array.h>
#include <iostream>
#include <memory>
#include <string>

int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  const auto capacity = std::stoull(argv[1]);
  constexpr size_t payload_bytes = 1292000;  // 5 streams x10Hz =64.6MB/sim-s.
  auto payload = std::shared_ptr<rcutils_uint8_array_t>(
    new rcutils_uint8_array_t(rcutils_get_zero_initialized_uint8_array()),
    [](rcutils_uint8_array_t * p) {
      const auto result = rcutils_uint8_array_fini(p);
      (void)result;
      delete p;
    });
  auto allocator = rcutils_get_default_allocator();
  if (rcutils_uint8_array_init(payload.get(), payload_bytes, &allocator) != RCUTILS_RET_OK) {
    return 3;
  }
  payload->buffer_length = payload_bytes;
  rosbag2_cpp::cache::MessageCacheCircularBuffer cache(capacity);
  const char * topics[] = {"/camera/color/image_raw", "/camera/depth/image_raw",
    "/camera/depth/camera_info", "/joint_states", "/tf"};
  for (int tick = 0; tick <= 160; ++tick) {
    for (const auto topic : topics) {
      auto msg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
      msg->serialized_data = payload;
      msg->time_stamp = static_cast<int64_t>(tick) * 100000000;
      msg->topic_name = topic;
      if (!cache.push(msg)) {return 4;}
    }
  }
  std::cout << "{\"capacity_bytes\":" << capacity << ",\"fixture_payload_bytes\":"
            << payload_bytes << ",\"rows\":[";
  bool first = true;
  for (const auto & msg : cache.data()) {
    if (!first) {std::cout << ',';}
    first = false;
    std::cout << "[\"" << msg->topic_name << "\"," << msg->time_stamp << ','
              << msg->serialized_data->buffer_length << ']';
  }
  std::cout << "]}\n";
}
