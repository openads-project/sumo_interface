#pragma once

#include <memory>
#include <string>

#include <SDL2/SDL.h>
#include <SDL2/SDL_ttf.h>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

struct InputState {
  bool throttle = false;
  bool brake = false;
  bool steer_left = false;
  bool steer_right = false;
  bool full_stop = false;
  bool reset = false;
  bool center_steer = false;
  bool toggle_reverse = false;
  bool toggle_manual_override = false;
  bool quit = false;
};

class ManualControlGui : public rclcpp::Node {
public:
  ManualControlGui();

  void update(const InputState &input, double dt);

  double current_speed() const;
  double current_steering() const;
  double max_speed() const;
  double max_steering() const;
  bool reverse_mode() const;
  bool manual_control_override_enabled() const;

private:
  void handleInput(const InputState &input, double dt);
  void publishThrottled();

  double max_speed_{};
  double max_steering_{};
  double accel_rate_{};
  double brake_rate_{};
  double freewheel_decay_{};
  double steering_rate_{};
  double steering_decay_{};
  double publish_rate_hz_{};

  double current_speed_{};
  double current_steering_{};
  bool reverse_mode_ = false;
  bool manual_control_override_ = false;

  rclcpp::Time last_pub_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr controls_manual_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr manual_control_override_pub_;
};

class GuiApp {
public:
  GuiApp(std::shared_ptr<ManualControlGui> node, int width, int height);
  ~GuiApp();

  GuiApp(const GuiApp &) = delete;
  GuiApp &operator=(const GuiApp &) = delete;

  void run();

private:
  InputState readInput(bool &running);
  void renderFrame();
  void drawHeader();
  void drawSpeedBar();
  void drawSteeringGauge();
  void drawFooter();
  void drawText(const std::string &text, int x, int y, SDL_Color color, TTF_Font *font);
  std::string fmtNumber(double value, int precision) const;

  std::shared_ptr<ManualControlGui> node_;
  int width_;
  int height_;
  SDL_Window *window_ = nullptr;
  SDL_Renderer *renderer_ = nullptr;
  TTF_Font *font_ = nullptr;
  TTF_Font *big_font_ = nullptr;
};
