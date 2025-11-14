// #include <rclcpp/rclcpp.hpp>
// #include <nav_msgs/msg/odometry.hpp>
// #include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
// #include <chrono>
// #include <vector>
// #include <string>
// #include <cmath>

// using namespace std::chrono_literals;

// class PitchControlNode : public rclcpp::Node
// {
// public:
//   PitchControlNode() : Node("pitch_control_node")
//   {
//     target_pitch_ = 0.349;
//     pitch_tolerance_ = 0.01;
//     burst_rpm_ = 900.0;
//     final_rpm_ = 700.0;
//     burst_interval_ = 1.0;
//     last_burst_time_ = this->now();

//     odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
//       "/eca_a9/odometry", 10, std::bind(&PitchControlNode::odomCallback, this, std::placeholders::_1));

//     thruster_pub_ = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
//       "/eca_sub/thrusters/id_0/input", 10);

//     for (int i = 0; i < 4; ++i)
//       fin_pubs_.push_back(this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
//         "/eca_sub/fins/id_" + std::to_string(i) + "/input", 10));

//     control_timer_ = this->create_wall_timer(100ms, std::bind(&PitchControlNode::controlLoop, this));
//   }

// private:
//   void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
//   {
//     current_pitch_ = msg->pose.pose.orientation.y;
//   }

//   void controlLoop()
//   {
//     double pitch_error = target_pitch_ - current_pitch_;
//     double now_sec = (this->now() - last_burst_time_).seconds();

//     if (!pitch_reached_)
//     {
//       if (std::abs(pitch_error) > pitch_tolerance_)
//       {
//         fin_values_ = {0.0, 0.6, -0.6, 0.0};
//         if (now_sec >= burst_interval_)
//         {
//           publishThruster(burst_rpm_);
//           last_burst_time_ = this->now();
//         }
//       }
//       else
//       {
//         pitch_reached_ = true;
//         fin_values_ = {0.0, 0.0, 0.0, 0.0};
//         publishFins();
//         publishThruster(final_rpm_);
//       }
//     }

//     if (!pitch_reached_)
//       publishFins();
//   }

//   void publishFins()
//   {
//     for (size_t i = 0; i < fin_pubs_.size(); ++i)
//     {
//       uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
//       fin_msg.data = fin_values_[i];
//       fin_msg.header.stamp = this->now();
//       fin_pubs_[i]->publish(fin_msg);
//     }
//   }

//   void publishThruster(double rpm)
//   {
//     uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
//     msg.data = rpm;
//     msg.header.stamp = this->now();
//     thruster_pub_->publish(msg);
//   }

//   rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
//   rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub_;
//   std::vector<rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr> fin_pubs_;
//   rclcpp::TimerBase::SharedPtr control_timer_;

//   double current_pitch_ = 0.0;
//   double target_pitch_;
//   double pitch_tolerance_;
//   double burst_rpm_, final_rpm_;
//   double burst_interval_;
//   rclcpp::Time last_burst_time_;
//   std::vector<double> fin_values_ = {0.0, 0.0, 0.0, 0.0};
//   bool pitch_reached_ = false;
// };

// int main(int argc, char **argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<PitchControlNode>());
//   rclcpp::shutdown();
//   return 0;
// }














// depth + attain ref depth -- works but not the right angle when depth attained
// ############################
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <uuv_gazebo_ros_plugins_msgs/msg/float_stamped.hpp>
#include <chrono>
#include <vector>
#include <string>
#include <cmath>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/transform_datatypes.h>

using namespace std::chrono_literals;

class PitchControlNode : public rclcpp::Node
{
public:
  PitchControlNode() : Node("pitch_control_node")
  {
    this->declare_parameter<double>("target_pitch", 0.349);
    this->declare_parameter<double>("pitch_tolerance", 0.01);
    this->declare_parameter<double>("burst_rpm", 900.0);
    this->declare_parameter<double>("final_rpm", 700.0);
    this->declare_parameter<double>("burst_interval", 1.0);
    this->declare_parameter<double>("reference_depth", -30.0);
    this->declare_parameter<double>("depth_hold_distance", 10.0);
    this->declare_parameter<double>("depth_kp", 0.5);
    this->declare_parameter<double>("fin_limit", 0.785398);

    target_pitch_ = this->get_parameter("target_pitch").as_double();
    pitch_tolerance_ = this->get_parameter("pitch_tolerance").as_double();
    burst_rpm_ = this->get_parameter("burst_rpm").as_double();
    final_rpm_ = this->get_parameter("final_rpm").as_double();
    burst_interval_ = this->get_parameter("burst_interval").as_double();
    reference_depth_ = this->get_parameter("reference_depth").as_double();
    depth_hold_distance_ = this->get_parameter("depth_hold_distance").as_double();
    depth_kp_ = this->get_parameter("depth_kp").as_double();
    fin_limit_ = this->get_parameter("fin_limit").as_double();

    current_thruster_rpm_ = 400.0;
    depth_status_pub_ = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>("/eca_a9/depth_reached", 10);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/eca_a9/odometry", 10, std::bind(&PitchControlNode::odomCallback, this, std::placeholders::_1));

    thruster_pub_ = this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
      "/eca_sub/thrusters/id_0/input", 10);

    for (int i = 0; i < 4; ++i)
      fin_pubs_.push_back(this->create_publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>(
        "/eca_sub/fins/id_" + std::to_string(i) + "/input", 10));

    control_timer_ = this->create_wall_timer(100ms, std::bind(&PitchControlNode::controlLoop, this));
    last_burst_time_ = this->now();
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    // current_pitch_ = msg->pose.pose.orientation.y;
    current_depth_ = msg->pose.pose.position.z;
    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    current_pitch_ = pitch;
    RCLCPP_INFO(this->get_logger(),"depth: %.2f pitch: %.2f ", current_depth_, current_pitch_);
  }

  //to publish depth status
  void publishDepthStatus(int status)
    {
        uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
            msg.data = status;
            msg.header.stamp = this->now();
            depth_status_pub_->publish(msg);
    }   


  void controlLoop()
  {
    double pitch_error = target_pitch_ - current_pitch_;
    double now_sec = (this->now() - last_burst_time_).seconds();
    publishDepthStatus(0);
    if (!pitch_reached_)
    {
      if (std::abs(pitch_error) > pitch_tolerance_)
      {
        if (fin_values_.empty())
          fin_values_ = {0.0, 0.6, -0.6, 0.0};
        if (now_sec >= burst_interval_)
        {
          publishThruster(burst_rpm_);
          last_burst_time_ = this->now();
          current_thruster_rpm_ = burst_rpm_;
        }
      }
      else
      {
        pitch_reached_ = true;
        if (fin_values_.empty())
          fin_values_ = {0.0, 0.6, -0.6, 0.0};
        publishFins();
        publishThruster(final_rpm_);
        current_thruster_rpm_ = final_rpm_;
      }
    }
    
    if (!depth_status_published_) {
    publishDepthStatus(0);
    }
    bool depth_close = std::abs(current_depth_ - reference_depth_) <= depth_hold_distance_;
    depth_reached_ = std::abs(current_depth_ - reference_depth_) <=1.5;
    if (depth_close && depth_reached_) {
        depth_status_published_ = true;
        depth_reached_ = false;
        RCLCPP_INFO(this->get_logger(), "Depth reached!");
        publishDepthStatus(1);

    }
    if (depth_close && !approaching_depth_)
    {
      approaching_depth_ = true;
      publishThruster(400.0);
      current_thruster_rpm_ = 400.0;
      RCLCPP_INFO(this->get_logger(), "Approaching target depth");
    }

    if (approaching_depth_)
    {
      double depth_error = reference_depth_ - current_depth_;
      double depth_control = depth_kp_ * depth_error;
      if (depth_control > fin_limit_) depth_control = fin_limit_;
      if (depth_control < -fin_limit_) depth_control = -fin_limit_;
      if (fin_values_.empty())
        fin_values_ = {0.0, 0.6, -0.6, 0.0};
      std::vector<double> adjusted = fin_values_;
      adjusted[0] = std::clamp(fin_values_[0] + depth_control * 0.5, -fin_limit_, fin_limit_);
      adjusted[1] = std::clamp(fin_values_[1] + depth_control * 1.0, -fin_limit_, fin_limit_);
      adjusted[2] = std::clamp(fin_values_[2] - depth_control * 1.0, -fin_limit_, fin_limit_);
      adjusted[3] = std::clamp(fin_values_[3] - depth_control * 0.5, -fin_limit_, fin_limit_);
      for (size_t i = 0; i < fin_pubs_.size(); ++i)
      {
        uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
        fin_msg.data = adjusted[i];
        fin_msg.header.stamp = this->now();
        fin_pubs_[i]->publish(fin_msg);
      }
    }
    else
    {
      if (!fin_values_.empty())
        publishFins();
    }

    maintainThrusterPublish();
  }

  void publishFins()
  {
    for (size_t i = 0; i < fin_pubs_.size(); ++i)
    {
      uuv_gazebo_ros_plugins_msgs::msg::FloatStamped fin_msg;
      fin_msg.data = std::clamp(fin_values_[i], -fin_limit_, fin_limit_);
      fin_msg.header.stamp = this->now();
      fin_pubs_[i]->publish(fin_msg);
    }
  }

  void publishThruster(double rpm)
  {
    uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
    msg.data = rpm;
    msg.header.stamp = this->now();
    thruster_pub_->publish(msg);
  }

  void maintainThrusterPublish()
  {
    uuv_gazebo_ros_plugins_msgs::msg::FloatStamped msg;
    msg.data = current_thruster_rpm_;
    msg.header.stamp = this->now();
    thruster_pub_->publish(msg);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr thruster_pub_;
  std::vector<rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr> fin_pubs_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::Publisher<uuv_gazebo_ros_plugins_msgs::msg::FloatStamped>::SharedPtr depth_status_pub_;


  double current_pitch_ = 0.0;
  double current_depth_ = 0.0;
  double target_pitch_;
  double pitch_tolerance_;
  double burst_rpm_, final_rpm_;
  double burst_interval_;
  rclcpp::Time last_burst_time_;
  std::vector<double> fin_values_;
  bool pitch_reached_ = false;
  double reference_depth_;
  double depth_hold_distance_; bool depth_reached_ = false;
  bool approaching_depth_ = false;
  double depth_kp_;
  double fin_limit_;
  double current_thruster_rpm_;
  bool depth_status_published_ = false;

};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PitchControlNode>());
  rclcpp::shutdown();
  return 0;
}











