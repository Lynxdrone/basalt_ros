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

#ifndef BASALT_ROS__IMAGE_SUBSCRIBER_HPP_
#define BASALT_ROS__IMAGE_SUBSCRIBER_HPP_

#include <basalt/optical_flow/optical_flow.h>
#include <tbb/concurrent_queue.h>

#include <map>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>
#include <vector>

namespace basalt_ros
{
class ImageSubscriber
{
  typedef sensor_msgs::msg::Image Image;
  typedef std::shared_ptr<const Image> ImageConstPtr;
  typedef tbb::concurrent_bounded_queue<basalt::OpticalFlowInput::Ptr>
    OpticalFlowInputQueue;
  typedef std::shared_ptr<OpticalFlowInputQueue> OpticalFlowInputQueuePtr;

public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  // one topic per camera, in calibration order. Images are grouped into a
  // frame when their stamps are within sync_tolerance of the first image's.
  // camera_timeout_ns > 0: a camera without image for that long (stamps of
  // the other cameras) is considered dropped out and frames are sent without
  // it (null image) until it is back; 0: frames wait for every camera.
  // stats_period_s > 0: per camera statistics logged with that wall period.
  ImageSubscriber(
    rclcpp::Node * node, const std::vector<std::string> & topics,
    int64_t sync_tolerance_ns, int64_t camera_timeout_ns = 0,
    double stats_period_s = 0.0);

  ~ImageSubscriber() {}

  OpticalFlowInputQueue * getQueue() { return queue_; }
  void setQueue(OpticalFlowInputQueue * q) { queue_ = q; }

private:
  typedef std::vector<ImageConstPtr> Frame;
  void imageCallback(size_t cam, const ImageConstPtr & img);
  void callback(const Frame & msg);
  // the cameras that timed out (to call with mutex_ held)
  void updateDeadCameras();
  bool isComplete(const Frame & f) const;
  // send-ready frames of pending_ moved to frames (to call with mutex_ held)
  void collectFrames(std::vector<Frame> * frames);
  void logStats();
  // ----- variables --
  rclcpp::Node * node_;
  std::vector<rclcpp::Subscription<Image>::SharedPtr> subs_;
  int64_t syncToleranceNs_{0};
  int64_t cameraTimeoutNs_{0};
  std::mutex mutex_;
  // incomplete frames by stamp of the first image received
  std::map<int64_t, Frame> pending_;
  int64_t lastFrameNs_{-1};  // stamp of the last frame sent to the queue
  int64_t latestNs_{-1};     // newest image stamp of any camera
  std::vector<int64_t> camLastNs_;  // newest image stamp of each camera
  std::vector<bool> camDead_;
  OpticalFlowInputQueue * queue_{nullptr};
  int64_t max_q_{0};
  uint64_t framesReceived_{0};
  rclcpp::Time lastTime_;
  // statistics since the last log (under mutex_)
  std::vector<uint64_t> statImages_, statStale_;
  uint64_t statFrames_{0}, statPartial_{0}, statIncomplete_{0};
  uint64_t statQueueDrops_{0};
  int64_t statMaxSpreadNs_{0};  // max stamp spread of the images of a frame
  rclcpp::TimerBase::SharedPtr statsTimer_;
};
}  // namespace basalt_ros
#endif  //  BASALT_ROS__IMAGE_SUBSCRIBER_HPP_
