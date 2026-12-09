// -*-c++-*--------------------------------------------------------------------
// Copyright 2023 Bernd Pfrommer <bernd.pfrommer@gmail.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "basalt_ros/optical_flow_publisher.hpp"

#include <algorithm>
#include <sstream>

namespace basalt_ros
{
OpticalFlowPublisher::OpticalFlowPublisher(
  rclcpp::Node * node, const std::string & topic, double stats_period_s)
: node_(node), topic_(topic), statsPeriodS_(stats_period_s)
{
  lastStats_ = std::chrono::steady_clock::now();
  pub_ =
    node_->create_publisher<basalt_vio_msgs::msg::OpticalFlowResult>(topic, 10);
}

void OpticalFlowPublisher::processingThread()
{
  basalt::OpticalFlowResult::Ptr data;
  for (;;) {
    inputQueue_.pop(data);
    if (!data) {
      break;  // done!
    }
    if (statsPeriodS_ > 0) {
      addStats(*data);
    }
    if (node_->count_subscribers(topic_) != 0) {
      basalt_vio_msgs::msg::OpticalFlowResult msg;
      msg.header.frame_id = "frame_id";  // XXX make configurable
      msg.header.stamp.sec = data->t_ns / 1000000000LL;
      msg.header.stamp.nanosec = data->t_ns % 1000000000LL;
      msg.observations.resize(data->observations.size());
      int obs_idx = 0;
      for (const Eigen::aligned_map<
             basalt::KeypointId, Eigen::AffineCompact2f> & map :
           data->observations) {
        msg.observations[obs_idx].keypoints.resize(map.size());
        int kp_idx = 0;
        for (const auto & kp : map) {
          basalt_vio_msgs::msg::KeyPointToAffine kp2Aff;
          kp2Aff.id = kp.first;
          for (int i = 0; i < 6; i++) {
            kp2Aff.affine_transform[i] = kp.second.data()[i];
          }
          msg.observations[obs_idx].keypoints[kp_idx] = kp2Aff;
          kp_idx++;
        }
        obs_idx++;
      }
      pub_->publish(msg);
    }
  }
}

void OpticalFlowPublisher::addStats(const basalt::OpticalFlowResult & data)
{
  const size_t n = data.observations.size();
  if (statPoints_.size() != n) {
    statPoints_.assign(n, 0);
    statEmpty_.assign(n, 0);
    statStereo_.assign((n + 1) / 2, 0);
  }
  statFrames_++;
  for (size_t c = 0; c < n; c++) {
    const auto & obs = data.observations[c];
    statPoints_[c] += obs.size();
    statEmpty_[c] += obs.empty() ? 1 : 0;
    if (c % 2 == 0 && c + 1 < n) {
      for (const auto & kv : data.observations[c + 1]) {
        statStereo_[c / 2] += obs.count(kv.first);
      }
    }
  }
  const auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration<double>(now - lastStats_).count() < statsPeriodS_) {
    return;
  }
  std::ostringstream ss;
  ss << "[tracking] " << statFrames_ << " frames, mean points per pair (cam0 cam1 stereo):";
  const double f = std::max<uint64_t>(statFrames_, 1);
  for (size_t c = 0; c < n; c += 2) {
    ss << " | pair " << c / 2 << ": " << static_cast<int>(statPoints_[c] / f);
    if (c + 1 < n) {
      ss << " " << static_cast<int>(statPoints_[c + 1] / f) << " "
         << static_cast<int>(statStereo_[c / 2] / f);
    }
    for (size_t k = c; k < std::min(c + 2, n); k++) {
      if (statEmpty_[k]) {
        ss << " (cam " << k << " empty in " << statEmpty_[k] << " frames)";
      }
    }
  }
  RCLCPP_INFO_STREAM(node_->get_logger(), ss.str());
  statFrames_ = 0;
  std::fill(statPoints_.begin(), statPoints_.end(), 0);
  std::fill(statStereo_.begin(), statStereo_.end(), 0);
  std::fill(statEmpty_.begin(), statEmpty_.end(), 0);
  lastStats_ = now;
}

void OpticalFlowPublisher::start()
{
  thread_ = std::thread(&OpticalFlowPublisher::processingThread, this);
}

}  // namespace basalt_ros
