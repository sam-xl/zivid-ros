// Copyright 2026 Zivid AS
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Zivid AS nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#pragma once

#include <Zivid/Color.h>
#include <Zivid/Image.h>
#include <Zivid/Point.h>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_ros/buffer.hpp>
#include <vector>

namespace zivid_camera
{
struct ProjectionPoints
{
  std::vector<Zivid::PointXYZ> points;
  std::vector<Zivid::ColorBGRA> colors;
};

tf2::Transform cameraFromCloud(
  const tf2_ros::Buffer & buffer, const std::string & camera_frame,
  const std_msgs::msg::Header & cloud_header);

ProjectionPoints prepareProjectionPoints(
  const sensor_msgs::msg::PointCloud2 & cloud, const tf2::Transform & camera_from_cloud);

Zivid::Image<Zivid::ColorBGRA> renderProjectionPoints(
  const Zivid::Resolution & resolution, const std::vector<Zivid::PointXY> & pixels,
  const std::vector<Zivid::ColorBGRA> & colors);
uint8_t max4(uint8_t v1, uint8_t v2, uint8_t v3, uint8_t v4);
void infillImage(const std::vector<Zivid::ColorBGRA> &image, const Zivid::Resolution &resolution, std::vector<Zivid::ColorBGRA> &result);
}  // namespace zivid_camera
