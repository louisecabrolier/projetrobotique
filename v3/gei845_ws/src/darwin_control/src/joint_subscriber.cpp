#include "darwin_control/joint_subscriber.h"
#include <iomanip>

JointSubscriber::JointSubscriber() : Node("joint_subscriber"), first_write_(true)
{
    fs.open("robot_state.txt");
    joint_names_ = {
        "j_pelvis_r", "j_thigh1_r", "j_thigh2_r", "j_tibia_r", "j_ankle1_r", "j_ankle2_r",
        "j_pelvis_l", "j_thigh1_l", "j_thigh2_l", "j_tibia_l", "j_ankle1_l", "j_ankle2_l"
    };

    subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", 10,
        std::bind(&JointSubscriber::jointPosCallback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "JointSubscriber initialisé, enregistrement dans 'robot_state.txt'...");
}

JointSubscriber::~JointSubscriber()
{
    if (fs.is_open()) {
        fs.close();
    }
}

void JointSubscriber::jointPosCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    if (!fs.is_open()) return;

    std::map<std::string, double> pos_map;
    for (size_t i = 0; i < msg->name.size(); ++i) {
        if (i < msg->position.size()) {
            pos_map[msg->name[i]] = msg->position[i];
        }
    }

    // Vérifier si tous les joints requis sont présents
    for (const auto &name : joint_names_) {
        if (pos_map.find(name) == pos_map.end()) {
            return; // message incomplet, on ignore
        }
    }

    double timestamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
    fs << std::fixed << std::setprecision(6) << timestamp;
    for (const auto &name : joint_names_) {
        fs << "\t" << pos_map[name];
    }
    fs << "\n";
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<JointSubscriber>());
    rclcpp::shutdown();
    return 0;
}
