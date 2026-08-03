#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>

#include "conveyorbelt_msgs/srv/conveyor_belt_control.hpp"
#include "production_line_control/outfeed_stop_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

class OutfeedAutoStop : public rclcpp::Node
{
public:
  using ConveyorControl =
    conveyorbelt_msgs::srv::ConveyorBeltControl;

  OutfeedAutoStop()
  : Node("outfeed_auto_stop")
  {
    range_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "/transfer_outfeed/photoeye/range",
      rclcpp::QoS(10).reliable(),
      [this](sensor_msgs::msg::Range::SharedPtr msg)
      {
        rangeCallback(msg);
      });

    stop_client_ = create_client<ConveyorControl>(
      "/transfer_outfeed/CONVEYORPOWER");

    ready_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/production_line/robot3_pick_ready",
      rclcpp::QoS(1).reliable().transient_local());

    reset_service_ = create_service<std_srvs::srv::Trigger>(
      "/production_line/reset_outfeed_auto_stop",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
      {
        resetCallback(response);
      });

    publishReady(false);

    RCLCPP_INFO(
      get_logger(),
      "等待物料：距离有限且小于0.40 m，连续3帧后停车");
  }

private:
  void rangeCallback(
    const sensor_msgs::msg::Range::SharedPtr msg)
  {
    if (stop_state_.triggered()) {
      return;
    }

    const bool detected =
      std::isfinite(msg->range) &&
      msg->range >= msg->min_range &&
      msg->range < 0.40F;

    const bool newly_triggered =
      stop_state_.observe(detected, 3U);

    if (detected) {
      RCLCPP_INFO(
        get_logger(),
        "检测距离：%.3f m，连续帧：%zu/3",
        static_cast<double>(msg->range),
        stop_state_.detectedFrames());
    }

    if (newly_triggered) {
      stopOutfeed();
    }
  }

  void stopOutfeed()
  {
    if (!stop_client_->wait_for_service(3s)) {
      RCLCPP_ERROR(get_logger(), "outfeed控制服务不可用");
      resetDetection();
      return;
    }

    auto request =
      std::make_shared<ConveyorControl::Request>();

    request->power = 0.0;

    stop_client_->async_send_request(
      request,
      [this](
        rclcpp::Client<ConveyorControl>::SharedFuture future)
      {
        try {
          const auto response = future.get();

          if (!response->success) {
            RCLCPP_ERROR(
              get_logger(),
              "outfeed停止服务返回失败");

            resetDetection();
            return;
          }

          publishReady(true);

          RCLCPP_INFO(
            get_logger(),
            "outfeed已自动停止，Robot3抓取就绪");
        } catch (const std::exception & exception) {
          RCLCPP_ERROR(
            get_logger(),
            "停止服务异常：%s",
            exception.what());

          resetDetection();
        }
      });
  }

  void publishReady(bool ready)
  {
    std_msgs::msg::Bool msg;
    msg.data = ready;
    ready_pub_->publish(msg);
  }

  void resetCallback(
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    stop_state_.reset();
    publishReady(false);

    response->success = true;
    response->message = "outfeed auto-stop reset";

    RCLCPP_INFO(
      get_logger(),
      "outfeed自动停车状态已复位");
  }

  void resetDetection()
  {
    stop_state_.reset();
    publishReady(false);
  }

  production_line_control::OutfeedStopState stop_state_;

  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr
    range_sub_;

  rclcpp::Client<ConveyorControl>::SharedPtr
    stop_client_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr
    ready_pub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr
    reset_service_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OutfeedAutoStop>());
  rclcpp::shutdown();
  return 0;
}
