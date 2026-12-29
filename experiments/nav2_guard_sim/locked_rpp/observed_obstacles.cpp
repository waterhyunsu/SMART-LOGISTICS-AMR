#include <nav2_costmap_2d/obstacle_layer.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <array>
#include <utility>

namespace moveit_field {
namespace cm = nav2_costmap_2d;
using Grid = nav_msgs::msg::OccupancyGrid;

// Trace the same rays on separate, initially unknown storage. Never clear the
// planner's persistent layer to discover which cells the current scan touched.
class Coverage : public cm::ObstacleLayer {
public:
  void trace(const cm::Costmap2D & grid, const cm::Observation & obs,
             const rclcpp::Clock::SharedPtr & clock) {
    clock_ = clock;
    setDefaultValue(cm::NO_INFORMATION);
    resizeMap(grid.getSizeInCellsX(), grid.getSizeInCellsY(), grid.getResolution(),
              grid.getOriginX(), grid.getOriginY());
    double x0=0, y0=0, x1=0, y1=0;
    raytraceFreespace(obs, &x0, &y0, &x1, &y1);
  }
};

class ObservedObstacles final : public cm::ObstacleLayer {
  Coverage seen_;
  rclcpp_lifecycle::LifecyclePublisher<Grid>::SharedPtr output_;
  std::string laser_;
  using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
  Gid laser_gid_{};
  int64_t last_ = 0;
  int64_t pending_ = 0;

  // ObservationBuffer does not retain per-sample DDS metadata. Reject a changed
  // or competing endpoint here. The owner must still match its own scan take.
  bool singleLaser() {
    auto node = node_.lock();
    if (!node) return false;
    const auto pubs = node->get_publishers_info_by_topic(laser_);
    if (pubs.size()!=1 || pubs[0].topic_type()!="sensor_msgs/msg/LaserScan" ||
        pubs[0].endpoint_gid()==Gid{}) return false;
    if (laser_gid_==Gid{}) laser_gid_ = pubs[0].endpoint_gid();
    return laser_gid_ == pubs[0].endpoint_gid();
  }

  bool fresh(int64_t stamp) const {
    const auto now = clock_->now().nanoseconds();
    return stamp > 0 && stamp <= now && now-stamp < 180000000;
  }

public:
  void onInitialize() override {
    ObstacleLayer::onInitialize();
    auto node = node_.lock();
    const auto source = node->get_parameter(name_+".observation_sources").as_string();
    const auto key = name_+"."+source+".";
    laser_ = node->get_parameter(key+"topic").as_string();
    if (rolling_window_ || global_frame_ != "map" || getDefaultValue()!=cm::NO_INFORMATION ||
        laser_.empty() || laser_.front()!='/' ||
        observation_buffers_.size()!=1 || marking_buffers_!=observation_buffers_ ||
        clearing_buffers_!=observation_buffers_ ||
        node->get_parameter(key+"data_type").as_string()!="LaserScan" ||
        node->get_parameter(key+"inf_is_valid").as_bool() ||
        node->get_parameter(key+"observation_persistence").as_double()!=0.) {
      throw std::invalid_argument("expected a fixed unknown map and one marking/clearing laser");
    }
    output_ = node->create_publisher<Grid>("/moveit/observed_occupancy",
                                            rclcpp::QoS(1).reliable().durability_volatile());
  }

  void activate() override {
    ObstacleLayer::activate();
    last_ = clock_->now().nanoseconds();
    output_->on_activate();
  }

  void deactivate() override {
    output_->on_deactivate();
    ObstacleLayer::deactivate();
  }

  void updateBounds(double x, double y, double yaw, double * x0, double * y0,
                    double * x1, double * y1) override {
    // The two base-class buffer reads must refer to the same observation.
    std::lock_guard<mutex_t> map(*getMutex());
    std::lock_guard<cm::ObservationBuffer> sample(*observation_buffers_.front());
    pending_ = 0;
    ObstacleLayer::updateBounds(x, y, yaw, x0, y0, x1, y1);
  }

  void raytraceFreespace(const cm::Observation & obs, double * x0, double * y0,
                         double * x1, double * y1) override {
    ObstacleLayer::raytraceFreespace(obs, x0, y0, x1, y1);
    const auto & cloud = *obs.cloud_;
    const auto stamp = rclcpp::Time(cloud.header.stamp).nanoseconds();
    if (stamp <= last_) return;
    // Consume rejected stamps too. A future-dated scan must not become fresh
    // just because Nav2 reads the same buffer when wall time catches up.
    last_ = stamp;
    if (cloud.header.frame_id != "map" || !cloud.width || !cloud.height ||
        !fresh(stamp) || !singleLaser()) return;
    seen_.trace(*this, obs, clock_);
    pending_ = stamp;
  }

  void updateCosts(cm::Costmap2D & master, int x0, int y0, int x1, int y1) override {
    std::lock_guard<mutex_t> map(*getMutex());
    const auto stamp = std::exchange(pending_, 0);
    Grid out;
    // Capture after marking and before robot footprint clearing or inflation.
    if (enabled_ && current_ && output_->is_activated() && fresh(stamp) &&
        seen_.getSizeInCellsX()==getSizeInCellsX() && seen_.getSizeInCellsY()==getSizeInCellsY()) {
      out.header.frame_id = global_frame_;
      out.header.stamp = rclcpp::Time(stamp);
      out.info.width = getSizeInCellsX();
      out.info.height = getSizeInCellsY();
      out.info.resolution = getResolution();
      out.info.origin.position.x = getOriginX();
      out.info.origin.position.y = getOriginY();
      out.info.origin.orientation.w = 1.;
      out.data.assign(static_cast<size_t>(out.info.width)*out.info.height, -1);
      for (size_t i=0; i<out.data.size(); ++i) {
        if (seen_.getCharMap()[i] != cm::FREE_SPACE) continue;
        if (costmap_[i] == cm::FREE_SPACE) out.data[i] = 0;
        if (costmap_[i] == cm::LETHAL_OBSTACLE) out.data[i] = 100;
      }
    }
    ObstacleLayer::updateCosts(master, x0, y0, x1, y1);
    if (!out.data.empty() && fresh(stamp)) output_->publish(out);
  }
};
}  // namespace moveit_field

PLUGINLIB_EXPORT_CLASS(moveit_field::ObservedObstacles, nav2_costmap_2d::Layer)
