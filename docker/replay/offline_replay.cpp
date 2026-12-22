// Deterministic replay: one measurement at a time, in time order, through the upstream HuskySystem.
// usage: offline_replay <wheel_imu.txt> <wheel_vel_input.txt>   (settings from the ROS parameter server)
#include <fstream>
#include <iostream>
#include <memory>
#include <vector>

#include "ros/ros.h"
#include "system/husky_system.hpp"
#include "utils/husky_data.hpp"

using Row = std::vector<double>;

static std::vector<Row> readRows(const char *path, size_t columns) {
  std::ifstream in(path);
  std::vector<Row> rows;
  Row row(columns);
  while (true) {
    for (double &x : row) {
      if (!(in >> x)) return rows;
    }
    rows.push_back(row);
  }
}

int main(int argc, char **argv) {
  ros::init(argc, argv, "offline_replay");
  if (argc < 3) return 2;
  ros::NodeHandle nh;
  const std::vector<Row> imu = readRows(argv[1], 7), vel = readRows(argv[2], 4);
  if (imu.size() < 2 || vel.empty()) return 2;
  husky_inekf::husky_data_t data;
  HuskySystem system(&nh, &data);
  std::vector<double> identity{1, 0, 0, 0};  // the logged IMU data are already in the body frame

  auto pushImu = [&](const Row &r) {
    sensor_msgs::Imu m;
    m.header.stamp = ros::Time(r[0]);
    m.orientation.w = 1;
    m.angular_velocity.x = r[1]; m.angular_velocity.y = r[2]; m.angular_velocity.z = r[3];
    m.linear_acceleration.x = r[4]; m.linear_acceleration.y = r[5]; m.linear_acceleration.z = r[6];
    data.imu_q.push(std::make_shared<husky_inekf::ImuMeasurement<double>>(m, identity));
  };
  auto pushVel = [&](const Row &r) {
    geometry_msgs::TwistStamped m;
    m.header.stamp = ros::Time(r[0]);
    m.twist.linear.x = r[1]; m.twist.linear.y = r[2]; m.twist.linear.z = r[3];
    data.wheel_velocity_q.push(std::make_shared<husky_inekf::VelocityMeasurement>(m));
  };

  pushImu(imu[0]);
  system.step();  // bias prior
  pushImu(imu[0]);
  pushVel(vel[0]);
  system.step();  // initial state
  size_t j = 0;
  for (size_t i = 1; i < imu.size(); ++i) {
    pushImu(imu[i]);
    system.step();
    const double next = i + 1 < imu.size() ? imu[i + 1][0] : 1e300;
    while (j < vel.size() && vel[j][0] < next) {
      pushVel(vel[j++]);
      system.step();
    }
  }
  std::cout << "[replay] " << imu.size() << " IMU, " << j << " wheel measurements" << std::endl;
  return 0;
}
