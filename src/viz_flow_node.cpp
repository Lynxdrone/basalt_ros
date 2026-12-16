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

#include <cv_bridge/cv_bridge.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>

#include <basalt_vio_msgs/msg/optical_flow_result.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

using namespace std::placeholders;

class VizFlow : public rclcpp::Node
{
public:
  typedef basalt_vio_msgs::msg::OpticalFlowResult OptFlow;
  typedef sensor_msgs::msg::Image Image;
  typedef message_filters::sync_policies::ExactTime<Image, OptFlow> SyncPolicy;
  typedef message_filters::Synchronizer<SyncPolicy> Sync;

  explicit VizFlow(const rclcpp::NodeOptions & options)
  : Node("viz_flow", rclcpp::NodeOptions(options))

  {
    sync_ = std::make_shared<Sync>(10);
    const auto qos = rmw_qos_profile_default;
    imageSub_ = std::make_shared<message_filters::Subscriber<Image>>(
      this, "left_image", qos);
    flowSub_ = std::make_shared<message_filters::Subscriber<OptFlow>>(
      this, "optical_flow", qos);
    imagePub_ = image_transport::create_publisher(this, "flow_image", qos);
    sync_ = std::make_shared<Sync>(SyncPolicy(10), *imageSub_, *flowSub_);
    sync_->registerCallback(std::bind(&VizFlow::flowCallback, this, _1, _2));
    drawTracks_ = this->declare_parameter<bool>("show_tracks", false);
    // index in observations[] of the camera whose image is on left_image
    // (calibration order: 0 = front left, 1 = front right, ...); -1 = all
    // cameras drawn on the same image (original behavior)
    camIndex_ = this->declare_parameter<int>("cam_index", -1);
    // one color per keypoint id: the same point has the same color in all
    // cameras, so stereo correspondences are visible side by side
    colorById_ = this->declare_parameter<bool>("color_by_id", false);
    cv::Mat hsv(1, 180, CV_8UC3);
    for (int h = 0; h < 180; h++) {
      hsv.at<cv::Vec3b>(0, h) = cv::Vec3b(h, 255, 255);
    }
    cv::cvtColor(hsv, idColors_, cv::COLOR_HSV2BGR);
  }

private:
  void flowCallback(
    const Image::ConstSharedPtr & imgMsg,
    const OptFlow::ConstSharedPtr & optFlow)
  {
    const auto imgPtr =
      cv_bridge::toCvShare(imgMsg, sensor_msgs::image_encodings::MONO8);
    const int h = imgPtr->image.rows;
    const int w = imgPtr->image.cols;
    cv::Mat img(h, w, CV_8UC3);
    cv::cvtColor(imgPtr->image, img, CV_GRAY2RGB);
    const cv::Scalar newKeypointColor(0, 255, 255);
    const cv::Scalar oldKeypointColor(0, 255, 0);
    const cv::Scalar trackColor(255, 255, 0);
    const int numObs = static_cast<int>(optFlow->observations.size());
    if (camIndex_ >= numObs) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "cam_index %d but optical flow has only %d cameras", camIndex_, numObs);
      return;
    }
    const int firstObs = camIndex_ >= 0 ? camIndex_ : 0;
    const int lastObs = camIndex_ >= 0 ? camIndex_ + 1 : numObs;
    size_t numDrawn = 0;
    for (int obs_idx = firstObs; obs_idx < lastObs; obs_idx++) {
      const auto & msg_obs = optFlow->observations[obs_idx];
      numDrawn += msg_obs.keypoints.size();
      for (size_t kp_idx = 0; kp_idx < msg_obs.keypoints.size(); kp_idx++) {
        const auto & kp = msg_obs.keypoints[kp_idx];
        const cv::Point2f p(kp.affine_transform[4], kp.affine_transform[5]);
        auto itb = tracks_.insert({kp.id, std::vector<cv::Point2f>()});
        auto & track = itb.first->second;
        track.push_back(p);
        cv::Scalar kpc = itb.second ? newKeypointColor : oldKeypointColor;
        if (colorById_) {
          const cv::Vec3b c =
            idColors_.at<cv::Vec3b>(0, (kp.id * 47) % idColors_.cols);
          kpc = cv::Scalar(c[0], c[1], c[2]);
        }
        if (drawTracks_) {
          for (size_t i = 0; i < track.size() - 1; i++) {
            cv::line(img, track[i], track[i + 1], trackColor, 1, cv::LINE_8);
          }
        }
        cv::circle(img, p, 3, kpc, -1);
      }
    }
    const std::string label =
      (camIndex_ >= 0 ? "cam" + std::to_string(camIndex_) : std::string("all")) +
      ": " + std::to_string(numDrawn) + " pts";
    cv::putText(
      img, label, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.9,
      cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
    cv::putText(
      img, label, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.9,
      cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
    cv_bridge::CvImage outMsg(imgMsg->header, "bgr8", img);
    imagePub_.publish(outMsg.toImageMsg());
  }
  // ----------- variables ---------
  std::shared_ptr<message_filters::Subscriber<Image>> imageSub_;
  std::shared_ptr<message_filters::Subscriber<OptFlow>> flowSub_;
  image_transport::Publisher imagePub_;
  std::map<uint32_t, std::vector<cv::Point2f>> tracks_;
  std::shared_ptr<Sync> sync_;
  bool drawTracks_{false};
  int camIndex_{-1};
  bool colorById_{false};
  cv::Mat idColors_;  // 1 x 180 BGR palette (fully saturated hues)
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<VizFlow>(rclcpp::NodeOptions());
  rclcpp::spin(node);  // should not return
  return (0);
}
