// Exercise the unmodified Dynamixel2Arduino slave and packet codec. Register
// the Waffle status/command subset and observe which callbacks actually run.
#include <utility/slave.h>
#include <vector>
#include "wheel_transport.hpp"
#include "wheel_status.hpp"
#include "../continuous/driver_cycle.hpp"

using Bytes = std::vector<uint8_t>;
static USBSerial usb;
static WheelPort port(usb);
static DYNAMIXEL::Slave slave(port, 0x5000);
static Bytes response;
static unsigned attempts;
static int fifo_result = 1024;
extern "C" int32_t CDC_Itf_Write(uint8_t *data, uint32_t length) {
  ++attempts;
  if (fifo_result < int32_t(length)) return fifo_result;
  response.assign(data, data + length);
  return int32_t(length);
}

// Obtain actual 24-byte output from #69, including signed angular velocity.
struct Capture {
  std::atomic<bool> guard_fault{false};
  uint8_t payload[24];
  template<class Select> bool write_guarded(Select select) {
    select(payload);
    return true;
  }
};
static Bytes host_command() {
  using namespace moveit_guard::continuous;
  const Binding id{Goal{1}, Gid(16, 'v'), {Gid(16, 'r'), Gid(16, 'j'), Gid(16, 'i'),
                   Gid(16, 'o')}, Gid(16, 'l'), Gid(16, 'n')};
  DriverCycle driver(id);
  Capture capture;
  constexpr int64_t ms = 1000000;
  for (uint32_t i = 1; i <= 8; ++i) {
    const moveit_guard::Time t{(5000 + 40*i)*ms, (9000 + 40*i)*ms};
    const auto stamp = t.wall - ms;
    Input in;
    in.sources = id;
    in.publishers = 1;
    in.active = in.unique_sensors = in.watchdog_ok = in.interlocks_ok = true;
    in.clearance_ok = in.localized = in.telemetry_ok = in.torque_on = true;
    in.buttons_clear = in.board_ok = true;
    in.voltage_cv = 1200;
    in.sample = Sample{t.mono-ms, 40*i, stamp, stamp, stamp};
    in.scan = Scan{stamp, true, 0};
    in.command = Twist{id.goal, id.sender, id.navigator, stamp, i == 8 ? .02 : 0.,
                       i == 8 ? -.05 : 0.};
    if (i == 6) in.manual = Approval{id.goal, t.mono-ms, Goal{}};
    assert(driver.poll(capture, [&] {return in;}, [&] {return t;}));
  }
  Bytes params{150, 0};
  params.insert(params.end(), capture.payload, capture.payload + 24);
  return params;
}

static Bytes packet(uint8_t instruction, Bytes params) {
  InfoToMakeDXLPacket_t info{};
  Bytes frame(256);
  assert(begin_make_dxl_packet(&info, 200, 2, instruction, 0, frame.data(), frame.size()) == DXL_LIB_OK);
  assert(add_param_to_dxl_packet(&info, params.data(), params.size()) == DXL_LIB_OK);
  assert(end_make_dxl_packet(&info) == DXL_LIB_OK);
  frame.resize(info.generated_packet_length);
  return frame;
}

static Bytes status(uint8_t error = 0) {
  InfoToParseDXLPacket_t info{};
  Bytes data(256);
  assert(begin_parse_dxl_packet(&info, 2, data.data(), data.size()) == DXL_LIB_OK);
  for (size_t i = 0; i < response.size(); ++i) {
    const auto result = parse_dxl_packet(&info, response[i]);
    assert(result == (i+1 == response.size() ? DXL_LIB_OK : DXL_LIB_PROCEEDING));
  }
  assert(info.id == 200 && info.inst_idx == DXL_INST_STATUS && info.err_idx == error);
  data.resize(info.recv_param_len);
  return data;
}

static std::vector<uint16_t> reads, writes;
static int32_t axes[6]{};
static bool reject;
static void receive(uint16_t addr, uint8_t &, void *) { reads.push_back(addr); }
static void command(uint16_t addr, uint8_t &error, void *) {
  writes.push_back(addr);
  if (addr == 150) {
    assert(axes[0] == 2 && axes[5] == 0);  // Z has not yet been applied.
    if (reject) error = DXL_ERR_ACCESS;
  }
  if (addr == 170) assert(axes[0] == 2 && axes[5] == -5);
}

int main(int argc, char **argv) {
  assert(argc == 2);
  const std::string test(argv[1]);
  slave.begin();
  assert(slave.setID(200));
  WheelStatus report{WheelStatus::approved, 0x01234567};
  assert(slave.addControlItem(WheelStatus::phase_addr, report.phase) == DXL_LIB_OK);
  assert(slave.addControlItem(WheelStatus::event_addr, report.event) == DXL_LIB_OK);
  for (int i = 0; i < 6; ++i) assert(slave.addControlItem(150 + 4*i, axes[i]) == DXL_LIB_OK);
  slave.setReadCallbackFunc(receive);
  slave.setWriteCallbackFunc(command);
  const auto read = packet(DXL_INST_READ, {0, 0, 174, 0});
  auto write = packet(DXL_INST_WRITE, host_command());
  const bool read_first = test == "read" || test == "queued" || test == "read_full";
  if (test == "bad_crc") write.back() ^= 1;
  if (test == "fragment") {
    usb.incoming.insert(usb.incoming.end(), write.begin(), write.end()-1);
    assert(slave.processPacket());
    assert(!attempts && writes.empty() && reads.empty() && port.take_tx_ok());
    usb.incoming.push_back(write.back());
  } else {
    if (read_first) usb.incoming.insert(usb.incoming.end(), read.begin(), read.end());
    if (!read_first || test == "queued")
      usb.incoming.insert(usb.incoming.end(), write.begin(), write.end());
  }
  reject = test == "reject";
  if (test == "read_full" || test == "write_full") fifo_result = 0;
  if (test == "disconnect") fifo_result = -1;
  if (test == "short_write") fifo_result = 3;
  // This version of Slave::txStatusPacket ignores the port's return count.
  // The separate WheelPort latch is essential even on a true result.
  assert(slave.processPacket());
  if (test == "bad_crc") {
    assert(!attempts && writes.empty() && reads.empty() && port.take_tx_ok());
    return 0;
  }
  assert(attempts == 1);
  if (fifo_result != 1024) {
    assert(!port.take_tx_ok() && response.empty());
    assert(port.take_tx_ok());
    assert(read_first ? reads.size() == 12 : writes.size() == 6);
    return 0;
  }
  assert(port.take_tx_ok());
  if (read_first) {
    assert(writes.empty());
    assert((reads == std::vector<uint16_t>{0, 6, 7, 9, 112, 116, 150, 154, 158, 162, 166, 170}));
    const auto data = status();
    assert(data.size() == 174);
    const uint8_t expected[] = {1, 2, 0x57, 0x4d, 0x67, 0x45, 0x23, 1};
    assert(!std::memcmp(data.data()+112, expected, sizeof(expected)));
    if (test != "queued") return 0;
    assert(usb.incoming.size() == write.size());
    assert(slave.processPacket() && port.take_tx_ok() && attempts == 2);
  }
  assert(usb.incoming.empty());
  if (reject) {
    assert((writes == std::vector<uint16_t>{150}));
    assert(status(DXL_ERR_ACCESS).empty());
    for (auto axis : axes) assert(axis == 0);
  } else {
    assert((writes == std::vector<uint16_t>{150, 154, 158, 162, 166, 170}));
    assert(status().empty());
    assert(axes[0] == 2 && axes[5] == -5);
    for (int i = 1; i <= 4; ++i) assert(!axes[i]);
  }
}
