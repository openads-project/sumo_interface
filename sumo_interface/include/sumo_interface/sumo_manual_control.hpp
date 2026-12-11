// Copyright Institute for Automotive Engineering (ika), RWTH Aachen University
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>

#include <SDL2/SDL.h>
#include <SDL2/SDL_ttf.h>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

/// Keyboard input of one GUI frame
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

/// Node publishing the manual ego control commands and the manual control override state from the keyboard input
class ManualControlGui : public rclcpp::Node {
 public:
  /// Declares the parameters and creates the publishers
  ManualControlGui();

  /**
   * @brief Applies the keyboard input of a GUI frame and publishes the controls, at most at publish_rate_hz
   *
   * @param input keyboard input
   * @param dt time since the previous frame in s
   */
  void update(const InputState& input, double dt);

  /// Commanded speed in m/s, negative when reversing
  double current_speed() const;
  /// Commanded steering angle in rad
  double current_steering() const;
  /// Maximum speed in m/s
  double max_speed() const;
  /// Maximum steering angle in rad
  double max_steering() const;
  /// Whether the vehicle drives in reverse
  bool reverse_mode() const;
  /// Whether the manual controls override the automated controls
  bool manual_control_override_enabled() const;

 private:
  /**
   * @brief Declares a ROS parameter and loads its value, with the current value of param as default
   *
   * @param name parameter name
   * @param param variable holding the default value, receives the loaded value
   * @param description parameter description
   */
  template <typename T>
  void declareAndLoadParameter(const std::string& name, T& param, const std::string& description);

  /// Updates speed, steering and modes from the keyboard input of a frame of dt seconds
  void handleInput(const InputState& input, double dt);
  /// Publishes the controls and the override state unless they were published less than 1 / publish_rate_hz ago
  void publishThrottled();

  double max_speed_ = 20.0;
  double max_steering_ = 0.6;
  double accel_rate_ = 3.0;
  double brake_rate_ = 6.0;
  double freewheel_decay_ = 2.5;
  double steering_rate_ = 1.5;
  double steering_decay_ = 2.5;
  double publish_rate_hz_ = 60.0;

  double current_speed_{};
  double current_steering_{};
  bool reverse_mode_ = false;
  bool manual_control_override_ = false;

  rclcpp::Time last_pub_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr controls_manual_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr manual_control_override_pub_;
};

/// SDL window that reads the keyboard and shows the state of the manual control node
class GuiApp {
 public:
  /**
   * @brief Opens the window
   *
   * @param node manual control node
   * @param width window width in px
   * @param height window height in px
   * @throws std::runtime_error if SDL, the window or the fonts cannot be initialized
   */
  GuiApp(std::shared_ptr<ManualControlGui> node, int width, int height);
  /// Closes the window and releases the SDL resources
  ~GuiApp();

  /// Not copyable, as it owns SDL resources
  GuiApp(const GuiApp&) = delete;
  /// Not copyable, as it owns SDL resources
  GuiApp& operator=(const GuiApp&) = delete;
  /// Not movable, as it owns SDL resources
  GuiApp(GuiApp&&) = delete;
  /// Not movable, as it owns SDL resources
  GuiApp& operator=(GuiApp&&) = delete;

  /// Runs the GUI loop until the window is closed, the user quits or ROS shuts down
  void run();

 private:
  /// Draws a frame
  void renderFrame();
  /// Draws the title and the key bindings
  void drawHeader();
  /// Draws the speed bar
  void drawSpeedBar();
  /// Draws the steering gauge
  void drawSteeringGauge();
  /// Draws the modes and the limits
  void drawFooter();
  /// Draws text with its top left corner at x, y
  void drawText(const std::string& text, int x, int y, SDL_Color color, TTF_Font* font);

  std::shared_ptr<ManualControlGui> node_;
  int width_;
  int height_;
  SDL_Window* window_ = nullptr;
  SDL_Renderer* renderer_ = nullptr;
  TTF_Font* font_ = nullptr;
  TTF_Font* big_font_ = nullptr;
};
