// Parser-only regression test and optional packet replay. No ROS node or device.
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <sstream>
#include <sys/stat.h>
#include "src/lipkg.cpp"

static void check(bool ok)
{
  if (!ok) throw std::runtime_error("LD08 packet order mismatch");
}

static void synthetic(const char * path)
{
  OrderLog log;
  check(log.open_new(path) && log.enabled() == (path != nullptr));
  LD08_LiPkg parser;
  constexpr int count = 240;
  int frames = 0;
  for (int k = 0; k < 3 * count + 12; k += 12) {
    LiDARFrameTypeDef packet{};
    packet.header = PKG_HEADER;
    packet.ver_len = PKG_VER_LEN;
    packet.speed = 3450;
    packet.start_angle = k % count * 150;
    packet.end_angle = packet.start_angle + 1650;
    packet.timestamp = k / 12 + 700;
    for (int j = 0; j < 12; ++j) {
      const auto index = (k+j) % count;
      // The close ray moves into a far ray's cell after bearing correction.
      packet.point[j].distance = index == 6 ? 0 : (index == 104 ? 200 : 2000);
      packet.point[j].confidence = index;
    }
    const auto bytes = reinterpret_cast<const uint8_t *>(&packet);
    for (size_t i = 0; i < sizeof(packet)-1; ++i) {
      packet.crc8 = CrcTable[packet.crc8 ^ bytes[i]];
    }
    if (!parser.Parse(bytes, sizeof(packet), 100000+k, 200000+k) || !parser.AssemblePacket()) continue;
    auto scan = parser.GetLaserScan();
    const auto & frame = parser.GetFrameData();
    ++frames;
    scan.header.stamp.sec = 12;
    scan.header.stamp.nanosec = frames;
    if (path) check(log.append(scan, frame, 100000+k, 200000+k));
    check(scan.ranges.size() == count && frame.sources.size() == count);
    int gaps = 0, close = 0;
    for (int i = 0; i < count; ++i) {
      const auto & source = frame.sources[i];
      if (!std::isfinite(scan.ranges[i])) {
        check(source.index == -1);
        ++gaps;
        continue;
      }
      const int index = static_cast<int>(scan.intensities[i]);
      check(source.index == index && index != 6);
      if (scan.ranges[i] < .3f) {
        ++close;
        check(index == 104);
      }
      check(source.packet_slot == index % 12);
      check(source.packet_wall_ns == 100000 + frames*count + index/12*12);
      check(source.packet_mono_ns == source.packet_wall_ns + 100000);
      check(source.packet_stamp == 700 + (frames * count + index) / 12);
    }
    check(gaps == 2 && close == 1);
  }
  check(frames == 2);
  if (!path) return;
  OrderLog duplicate;
  check(!duplicate.open_new(path));
  struct stat info{};
  check(stat(path, &info) == 0 && (info.st_mode & 0777) == 0600);
  std::ifstream saved(path);
  for (int frame = 1; frame <= frames; ++frame) {
    std::string line;
    check(bool(std::getline(saved, line)));
    std::istringstream row(line);
    int64_t stamp, wall, mono;
    float start, step;
    check(bool(row >> stamp >> wall >> mono >> start >> step));
    check(stamp == 12000000000LL + frame && wall == 100000 + (frame+1)*count);
    check(mono == wall+100000 && step > 0);
    for (int i = 0; i < count; ++i) {
      std::string depth;
      int index, tick, slot;
      check(bool(row >> depth >> index >> tick >> slot >> wall >> mono));
      if (index == -1) {
        check(std::isnan(std::stof(depth)) && !tick && !slot && !wall && !mono);
      } else {
        check(tick == 700+(frame*count+index)/12 && slot == index%12);
        check(wall == 100000+frame*count+index/12*12 && mono == wall+100000);
        check((std::stof(depth) < .3f) == (index == 104));
      }
    }
    check(row.eof());
  }
  check(saved.peek() == EOF);
}

int main(int argc, char ** argv)
{
  if (argc == 3 && std::string(argv[1]) == "--test-log") {
    synthetic(argv[2]);
    return 0;
  }
  synthetic(nullptr);
  if (argc == 1) return 0;
  check(argc == 2);
  std::ifstream input(argv[1], std::ios::binary);
  check(input.good());
  LD08_LiPkg parser;
  std::cout << std::setprecision(10);
  while (input.peek() != EOF) {
    uint64_t wall, mono;
    uint32_t size;
    uint8_t bytes[4096];
    input.read(reinterpret_cast<char *>(&wall), 8);
    input.read(reinterpret_cast<char *>(&mono), 8);
    input.read(reinterpret_cast<char *>(&size), 4);
    check(input.good() && size && size <= sizeof(bytes));
    input.read(reinterpret_cast<char *>(bytes), size);
    check(input.good());
    if (!parser.Parse(bytes, size) || !parser.AssemblePacket()) continue;
    const auto scan = parser.GetLaserScan();
    const auto & frame = parser.GetFrameData();
    check(scan.ranges.size() == frame.sources.size());
    std::cout << wall << ' ' << scan.angle_min << ' ' << scan.angle_increment;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const auto & source = frame.sources[i];
      check((source.index >= 0) == std::isfinite(scan.ranges[i]));
      std::cout << ' ' << scan.ranges[i] << ' ' << source.index << ' '
                << source.packet_stamp << ' ' << int(source.packet_slot);
    }
    std::cout << '\n';
  }
}
