// #include <memory>
// #include <nav_msgs/msg/odometry.hpp>
// #include <std_msgs/msg/string.hpp>
// #include <rclcpp/rclcpp.hpp>

// class OdomPublisher : public rclcpp::Node{
//     public:
//         OdomPublisher()
//         {
//             odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>(
//                 "~/odom", rclcpp::SystemDefaultsQoS());
//             RCLCPP_INFO(this->get_logger(), "Odom publisher created.");
//             timer_ = this->create_wall_timer(
//                 std::chrono::milliseconds(1000),
//                 [this]() {
//                     nav_msgs::msg::Odometry odom;
//                     odom_publisher_->publish(odom);
//                     RCLCPP_INFO(this->get_logger(), "Odom published");
//                 });
//             RCLCPP_INFO(this->get_logger(), "Odom timer created");    
//         }
//         // tf2_ros::TransformBroadcaster tf_broadcaster_{this};
//     private:
//         void timer_callback();


//         rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
//         rclcpp::TimerBase::SharedPtr timer_;


// };