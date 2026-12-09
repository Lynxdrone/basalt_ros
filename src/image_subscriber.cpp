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

#include "basalt_ros/image_subscriber.hpp"

#include <chrono>
#include <cstdlib>
#include <sstream>
#include <functional>
#include <stdexcept>
#include <string>

namespace basalt_ros
{
// frames kept waiting for their missing images
static constexpr size_t MAX_PENDING_FRAMES = 100;

static int64_t to_ns(const builtin_interfaces::msg::Time & t)
{
  return t.sec * 1000000000LL + t.nanosec;
}

ImageSubscriber::ImageSubscriber(
  rclcpp::Node * node, const std::vector<std::string> & topics,
  int64_t sync_tolerance_ns, int64_t camera_timeout_ns, double stats_period_s)
: node_(node),
  syncToleranceNs_(sync_tolerance_ns),
  cameraTimeoutNs_(camera_timeout_ns),
  camLastNs_(topics.size(), -1),
  camDead_(topics.size(), false),
  statImages_(topics.size(), 0),
  statStale_(topics.size(), 0)
{
  std::string list;
  for (size_t cam = 0; cam < topics.size(); cam++) {
    subs_.push_back(node_->create_subscription<Image>(
      topics[cam], 10, [this, cam](const ImageConstPtr msg) {
        imageCallback(cam, msg);
      }));
    list += "\n  cam " + std::to_string(cam) + ": " + subs_.back()->get_topic_name();
  }
  RCLCPP_INFO_STREAM(
    node_->get_logger(),
    topics.size() << " image topics (stereo pairs (0,1), (2,3), ...), sync tolerance "
                  << syncToleranceNs_ * 1e-6 << " ms, camera timeout "
                  << (cameraTimeoutNs_ > 0 ? std::to_string(cameraTimeoutNs_ * 1e-9) + " s"
                                           : std::string("off (wait for every camera)"))
                  << ":" << list);
  lastTime_ = node_->now();
  if (stats_period_s > 0) {
    statsTimer_ = node_->create_wall_timer(
      std::chrono::duration<double>(stats_period_s), [this]() { logStats(); });
  }
}

static int64_t frame_stamp(const std::vector<sensor_msgs::msg::Image::ConstSharedPtr> & f)
{
  // stamp of the first camera with an image (camera 0 when it has one)
  for (const auto & m : f) {
    if (m) {
      return to_ns(m->header.stamp);
    }
  }
  return -1;
}

void ImageSubscriber::updateDeadCameras()
{
  if (cameraTimeoutNs_ <= 0) {
    return;
  }
  for (size_t cam = 0; cam < camDead_.size(); cam++) {
    const bool dead = latestNs_ - camLastNs_[cam] > cameraTimeoutNs_;
    if (dead != camDead_[cam]) {
      camDead_[cam] = dead;
      if (dead) {
        RCLCPP_WARN_STREAM(
          node_->get_logger(),
          "cam " << cam << " (" << subs_[cam]->get_topic_name() << "): no image for "
                 << (latestNs_ - camLastNs_[cam]) * 1e-9
                 << " s, frames are sent without it");
      } else {
        RCLCPP_INFO_STREAM(
          node_->get_logger(),
          "cam " << cam << " (" << subs_[cam]->get_topic_name() << ") is back");
      }
    }
  }
}

bool ImageSubscriber::isComplete(const Frame & f) const
{
  for (size_t cam = 0; cam < f.size(); cam++) {
    if (!f[cam] && !camDead_[cam]) {
      return false;
    }
  }
  return true;
}

void ImageSubscriber::collectFrames(std::vector<Frame> * frames)
{
  for (auto p = pending_.begin(); p != pending_.end();) {
    if (!isComplete(p->second)) {
      ++p;
      continue;
    }
    // older frames can no longer complete: dropped
    statIncomplete_ += std::distance(pending_.begin(), p);
    const Frame & f = p->second;
    const int64_t t = frame_stamp(f);
    if (t > lastFrameNs_) {
      int64_t t_min = t, t_max = t;
      bool partial = false;
      for (const auto & m : f) {
        if (m) {
          t_min = std::min(t_min, to_ns(m->header.stamp));
          t_max = std::max(t_max, to_ns(m->header.stamp));
        } else {
          partial = true;
        }
      }
      statMaxSpreadNs_ = std::max(statMaxSpreadNs_, t_max - t_min);
      statFrames_++;
      statPartial_ += partial ? 1 : 0;
      lastFrameNs_ = t;
      frames->push_back(f);
    }
    p = pending_.erase(pending_.begin(), std::next(p));
  }
}

void ImageSubscriber::imageCallback(size_t cam, const ImageConstPtr & img)
{
  std::vector<Frame> frames;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const int64_t t = to_ns(img->header.stamp);
    statImages_[cam]++;
    if (t <= lastFrameNs_) {
      // basalt needs strictly increasing frame stamps (the ZED sim repeats some)
      statStale_[cam]++;
      RCLCPP_WARN_STREAM_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "dropping image " << t << " of cam " << cam
                          << ", not newer than last frame " << lastFrameNs_);
      return;
    }
    if (latestNs_ < 0) {
      // first image: every camera starts its timeout now
      std::fill(camLastNs_.begin(), camLastNs_.end(), t);
    }
    camLastNs_[cam] = std::max(camLastNs_[cam], t);
    latestNs_ = std::max(latestNs_, t);
    updateDeadCameras();

    auto it = pending_.end();
    for (auto p = pending_.begin(); p != pending_.end(); ++p) {
      if (std::llabs(p->first - t) <= syncToleranceNs_ && !p->second[cam]) {
        it = p;
        break;
      }
    }
    if (it == pending_.end()) {
      it = pending_.emplace(t, Frame(subs_.size())).first;
      if (it->second[cam]) {
        return;  // same stamp twice from this camera
      }
    }
    it->second[cam] = img;
    collectFrames(&frames);
    while (pending_.size() > MAX_PENDING_FRAMES) {
      pending_.erase(pending_.begin());
      statIncomplete_++;
    }
  }
  for (const auto & f : frames) {
    callback(f);
  }
}

void ImageSubscriber::logStats()
{
  std::ostringstream ss;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ss << "frames " << statFrames_ << " (partial " << statPartial_ << "), dropped incomplete "
       << statIncomplete_ << ", queue drops " << statQueueDrops_ << ", max stamp spread "
       << statMaxSpreadNs_ * 1e-6 << " ms, pending " << pending_.size() << " | images/cam:";
    for (size_t cam = 0; cam < statImages_.size(); cam++) {
      ss << " " << cam << ":" << statImages_[cam];
      if (statStale_[cam]) {
        ss << "(stale " << statStale_[cam] << ")";
      }
      if (camDead_[cam]) {
        ss << "(DEAD)";
      }
      statImages_[cam] = statStale_[cam] = 0;
    }
    statFrames_ = statPartial_ = statIncomplete_ = statQueueDrops_ = 0;
    statMaxSpreadNs_ = 0;
  }
  RCLCPP_INFO_STREAM(node_->get_logger(), "[images] " << ss.str());
}

void ImageSubscriber::callback(const Frame & msg)
{
  basalt::OpticalFlowInput::Ptr data(new basalt::OpticalFlowInput);

  const size_t NUM_CAMS = msg.size();
  data->img_data.resize(NUM_CAMS);
  data->t_ns = frame_stamp(msg);
  for (size_t i = 0; i < NUM_CAMS; i++) {
    if (!msg[i]) {
      continue;  // camera dropped out: null image, skipped by the optical flow
    }
    const auto & img = *msg[i];
    data->img_data[i].exposure =
      0;  /// XXX  RS2_FRAME_METADATA_ACTUAL_EXPOSURE * 1e-6

    data->img_data[i].img.reset(
      new basalt::ManagedImage<uint16_t>(img.width, img.height));

    uint16_t * data_out = data->img_data[i].img->ptr;
    // color images (e.g. Isaac Sim rgb8) are converted to gray:
    // Y = (77 R + 150 G + 29 B) / 256, stored in the high byte
    const std::string & enc = img.encoding;
    size_t ch = 1, r = 0, b = 0;
    if (enc == "rgb8") {
      ch = 3, r = 0, b = 2;
    } else if (enc == "bgr8") {
      ch = 3, r = 2, b = 0;
    } else if (enc == "rgba8") {
      ch = 4, r = 0, b = 2;
    } else if (enc == "bgra8") {
      ch = 4, r = 2, b = 0;
    } else if (enc != "mono8" && enc != "8UC1") {
      RCLCPP_ERROR_STREAM_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "unsupported image encoding " << enc << ", need mono8/rgb8/bgr8/rgba8/bgra8");
      return;
    }
    for (size_t y = 0; y < img.height; y++) {
      const uint8_t * data_in = &img.data[y * img.step];
      uint16_t * out = data_out + y * img.width;
      if (ch == 1) {
        for (size_t x = 0; x < img.width; x++) {
          out[x] = data_in[x] << 8;
        }
      } else {
        for (size_t x = 0; x < img.width; x++) {
          const uint8_t * p = data_in + x * ch;
          out[x] = static_cast<uint16_t>(77 * p[r] + 150 * p[1] + 29 * p[b]);
        }
      }
    }
  }

  framesReceived_++;
  if (framesReceived_ == 100) {
    const auto t = node_->now();
    const auto dt = t - lastTime_;
    RCLCPP_INFO_STREAM(
      node_->get_logger(),
      "received imag frame rate: " << framesReceived_ * 1e9 / dt.nanoseconds());
    framesReceived_ = 0;
    lastTime_ = t;
  }

  if (queue_) {
    if (!queue_->try_push(data)) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        statQueueDrops_++;
      }
      RCLCPP_WARN_STREAM(
        node_->get_logger(),
        "image frame " << data->t_ns << " dropped due to queue overflow");
    }
    max_q_ = std::max(queue_->size(), max_q_);
  }
}
}  // namespace basalt_ros
