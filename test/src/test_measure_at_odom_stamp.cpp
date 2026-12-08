/*
 * Copyright (c) 2026, the mcl_3dl authors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the copyright holder nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <ros/ros.h>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace
{
constexpr double ANGULAR_VEL = 1.0;
constexpr double CLOUD_LATENCY = 0.1;

struct Point
{
  float x, y, z;
};

// The pillar breaks the symmetry of the rectangular room, which would make the yaw ambiguous.
std::vector<Point> roomPoints()
{
  std::vector<Point> points;
  const auto wall = [&points](const float x0, const float y0, const float x1, const float y1)
  {
    const int n = static_cast<int>(std::hypot(x1 - x0, y1 - y0) / 0.1);
    for (int i = 0; i <= n; ++i)
    {
      for (float z = 0.1; z < 2.0; z += 0.2)
      {
        points.push_back(Point{x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, z});
      }
    }
  };
  wall(-3, -2, 3, -2);
  wall(3, -2, 3, 2);
  wall(3, 2, -3, 2);
  wall(-3, 2, -3, -2);
  wall(1.0, 0.5, 1.6, 0.5);
  wall(1.6, 0.5, 1.6, 1.0);
  wall(1.6, 1.0, 1.0, 1.0);
  wall(1.0, 1.0, 1.0, 0.5);
  return points;
}

sensor_msgs::PointCloud2 toCloud(const std::vector<Point>& points, const std::string& frame_id, const double yaw)
{
  sensor_msgs::PointCloud2 cloud;
  cloud.header.frame_id = frame_id;
  cloud.height = 1;
  cloud.is_bigendian = false;
  cloud.is_dense = false;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
      4,
      "x", 1, sensor_msgs::PointField::FLOAT32,
      "y", 1, sensor_msgs::PointField::FLOAT32,
      "z", 1, sensor_msgs::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::PointField::FLOAT32);
  modifier.resize(points.size());
  cloud.width = points.size();
  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
  const float c = std::cos(-yaw);
  const float s = std::sin(-yaw);
  for (const Point& p : points)
  {
    *iter_x = c * p.x - s * p.y;
    *iter_y = s * p.x + c * p.y;
    *iter_z = p.z;
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }
  return cloud;
}

geometry_msgs::Quaternion yawToMsg(const double yaw)
{
  geometry_msgs::Quaternion q;
  q.z = std::sin(yaw / 2);
  q.w = std::cos(yaw / 2);
  return q;
}
}  // namespace

class MeasureAtOdomStamp : public ::testing::Test
{
protected:
  ros::NodeHandle nh_;
  ros::Publisher pub_mapcloud_;
  ros::Publisher pub_cloud_;
  ros::Publisher pub_imu_;
  ros::Publisher pub_odom_;
  ros::Publisher pub_init_;
  tf2_ros::TransformBroadcaster tfb_;
  tf2_ros::Buffer tfbuf_;
  tf2_ros::TransformListener tfl_;

  void publishOdom(const ros::Time& stamp, const double yaw)
  {
    nav_msgs::Odometry odom;
    odom.header.frame_id = "odom";
    odom.header.stamp = stamp;
    odom.child_frame_id = "base_link";
    odom.pose.pose.orientation = yawToMsg(yaw);
    pub_odom_.publish(odom);

    geometry_msgs::TransformStamped trans;
    trans.header = odom.header;
    trans.child_frame_id = "base_link";
    trans.transform.rotation = odom.pose.pose.orientation;
    tfb_.sendTransform(trans);

    sensor_msgs::Imu imu;
    imu.header.frame_id = "base_link";
    imu.header.stamp = stamp;
    imu.orientation.w = 1;
    imu.linear_acceleration.z = 9.8;
    pub_imu_.publish(imu);
  }

public:
  MeasureAtOdomStamp()
    : tfl_(tfbuf_)
  {
    pub_mapcloud_ = nh_.advertise<sensor_msgs::PointCloud2>("mapcloud", 1, true);
    pub_cloud_ = nh_.advertise<sensor_msgs::PointCloud2>("cloud", 1);
    pub_imu_ = nh_.advertise<sensor_msgs::Imu>("imu/data", 1);
    pub_odom_ = nh_.advertise<nav_msgs::Odometry>("odom", 1);
    pub_init_ = nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("initialpose", 1, true);
  }
};

TEST_F(MeasureAtOdomStamp, MapOdomStaysWhileTurning)
{
  const std::vector<Point> room = roomPoints();
  pub_mapcloud_.publish(toCloud(room, "map", 0));

  geometry_msgs::PoseWithCovarianceStamped init;
  init.header.frame_id = "map";
  init.header.stamp = ros::Time::now();
  init.pose.pose.orientation.w = 1;
  init.pose.covariance[0] = init.pose.covariance[7] = 0.05 * 0.05;
  init.pose.covariance[35] = 0.02 * 0.02;
  pub_init_.publish(init);

  constexpr double RATE = 100.0;
  constexpr int CLOUD_EVERY = 5;
  constexpr double TIMEOUT = 10.0;
  constexpr double TURN = 2.0;
  // Skips the transient while the particles follow the start of the rotation.
  constexpr double SETTLE = 0.5;
  std::vector<double> map_odom_yaws_while_turning;
  const ros::Time begin = ros::Time::now();
  // The turn starts once map->odom is published, which means mcl_3dl has the map and the initial pose.
  ros::Time turn_begin;
  const auto yaw_at = [&turn_begin](const ros::Time& t)
  {
    return (turn_begin.isZero() || t < turn_begin) ? 0.0 : ANGULAR_VEL * (t - turn_begin).toSec();
  };
  ros::Rate rate(RATE);
  for (int i = 0; ros::ok(); ++i)
  {
    const ros::Time now = ros::Time::now();
    if (turn_begin.isZero() ? (now - begin).toSec() > TIMEOUT : (now - turn_begin).toSec() > TURN)
      break;
    publishOdom(now, yaw_at(now));
    if (turn_begin.isZero())
    {
      if (tfbuf_.canTransform("map", "odom", ros::Time(0)))
        turn_begin = now;
    }
    else if ((now - turn_begin).toSec() > SETTLE)
    {
      const geometry_msgs::TransformStamped map_odom = tfbuf_.lookupTransform("map", "odom", ros::Time(0));
      map_odom_yaws_while_turning.push_back(tf2::getYaw(map_odom.transform.rotation));
    }
    if (i % CLOUD_EVERY == 0 && (now - begin).toSec() > CLOUD_LATENCY)
    {
      const ros::Time stamp = now - ros::Duration(CLOUD_LATENCY);
      sensor_msgs::PointCloud2 cloud = toCloud(room, "base_link", yaw_at(stamp));
      cloud.header.stamp = stamp;
      pub_cloud_.publish(cloud);
    }
    ros::spinOnce();
    rate.sleep();
  }
  ASSERT_TRUE(ros::ok());
  ASSERT_FALSE(turn_begin.isZero()) << "map->odom was not published";

  ASSERT_GT(map_odom_yaws_while_turning.size(), 10u);
  double max_err = 0;
  for (const double yaw : map_odom_yaws_while_turning)
  {
    max_err = std::max(max_err, std::abs(yaw));
  }
  // The robot turns at the origin of both map and odom, so the true map->odom is identity.
  // Without measure_at_odom_stamp, its yaw drifts toward ANGULAR_VEL * CLOUD_LATENCY.
  EXPECT_LT(max_err, 0.035) << "max map->odom yaw error while turning: " << max_err << " rad";
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "test_measure_at_odom_stamp");
  ros::NodeHandle nh;  // workaround to keep the test node during the process life time

  return RUN_ALL_TESTS();
}
