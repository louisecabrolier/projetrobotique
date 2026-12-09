#ifndef JOINT_SUBSCRIBER_H
#define JOINT_SUBSCRIBER_H

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <fstream>
#include <vector>
#include <string>
#include <map>

class JointSubscriber : public rclcpp::Node
{
public:
    JointSubscriber();
    ~JointSubscriber();

private:
    void jointPosCallback(const sensor_msgs::msg::JointState::SharedPtr msg);
    std::ofstream fs;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
    std::vector<std::string> joint_names_;
    bool first_write_;
};

#endif
