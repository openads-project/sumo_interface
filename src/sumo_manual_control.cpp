#include "sumo_its_interface/sumo_manual_control.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

inline double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

inline double approach(double value, double target, double rate, double dt) {
  const double step = rate * dt;
  if (std::fabs(target - value) <= step) {
    return target;
  }
  return value + (target > value ? step : -step);
}

// Simple RAII helpers to clean SDL resources
struct SdlTexture {
  SDL_Texture *ptr = nullptr;
  ~SdlTexture() {
    if (ptr) SDL_DestroyTexture(ptr);
  }
};

struct SdlSurface {
  SDL_Surface *ptr = nullptr;
  ~SdlSurface() {
    if (ptr) SDL_FreeSurface(ptr);
  }
};
}  // namespace

ManualControlGui::ManualControlGui()
    : Node("manual_control") {
  max_speed_ = this->declare_parameter<double>("max_speed", 20.0);
  max_steering_ = this->declare_parameter<double>("max_steering", 0.6);
  accel_rate_ = this->declare_parameter<double>("accel_rate", 3.0);           // m/s^2
  brake_rate_ = this->declare_parameter<double>("brake_rate", 6.0);           // m/s^2 toward 0
  freewheel_decay_ = this->declare_parameter<double>("speed_decay", 2.5);     // m/s^2 toward 0
  steering_rate_ = this->declare_parameter<double>("steering_rate", 1.5);     // rad/s
  steering_decay_ = this->declare_parameter<double>("steering_decay", 2.5);   // rad/s toward 0
  publish_rate_hz_ = this->declare_parameter<double>("publish_rate_hz", 60.0);

  controls_manual_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("~/controls_manual", 10);
  manual_control_override_pub_ = this->create_publisher<std_msgs::msg::Bool>("~/manual_control_override", 10);

  RCLCPP_INFO(this->get_logger(),
              "SUMO manual control started. Publishing manual controls on %s and override state on %s",
              controls_manual_pub_->get_topic_name(),
              manual_control_override_pub_->get_topic_name());
}

void ManualControlGui::update(const InputState &input, double dt) {
  handleInput(input, dt);
  publishThrottled();
}

double ManualControlGui::current_speed() const { return current_speed_; }
double ManualControlGui::current_steering() const { return current_steering_; }
double ManualControlGui::max_speed() const { return max_speed_; }
double ManualControlGui::max_steering() const { return max_steering_; }
bool ManualControlGui::reverse_mode() const { return reverse_mode_; }
bool ManualControlGui::manual_control_override_enabled() const { return manual_control_override_; }

void ManualControlGui::handleInput(const InputState &input, double dt) {
  if (input.toggle_reverse) {
    reverse_mode_ = !reverse_mode_;
  }

  if (input.toggle_manual_override) {
    manual_control_override_ = !manual_control_override_;
    RCLCPP_INFO(this->get_logger(), "Manual control override %s",
                manual_control_override_ ? "enabled" : "disabled");
  }

  const bool manual_driving_input = input.throttle || input.brake || input.steer_left || input.steer_right || input.full_stop;
  if (!input.toggle_manual_override && !manual_control_override_ && manual_driving_input) {
    manual_control_override_ = true;
    RCLCPP_INFO(this->get_logger(), "Manual control override enabled by keyboard input");
  }

  if (input.reset) {
    current_speed_ = 0.0;
    current_steering_ = 0.0;
  }

  if (input.full_stop) {
    current_speed_ = 0.0;
  }

  const double direction = reverse_mode_ ? -1.0 : 1.0;

  if (input.throttle) {
    current_speed_ += direction * accel_rate_ * dt;
  }
  if (input.brake) {
    current_speed_ = approach(current_speed_, 0.0, brake_rate_, dt);
  }
  if (!input.throttle && !input.brake) {
    current_speed_ = approach(current_speed_, 0.0, freewheel_decay_, dt);
  }

  current_speed_ = clamp(current_speed_, -max_speed_, max_speed_);

  if (input.center_steer) {
    current_steering_ = 0.0;
  }

  if (input.steer_left) {
    current_steering_ += steering_rate_ * dt;
  }
  if (input.steer_right) {
    current_steering_ -= steering_rate_ * dt;
  }
  if (!input.steer_left && !input.steer_right) {
    current_steering_ = approach(current_steering_, 0.0, steering_decay_, dt);
  }

  current_steering_ = clamp(current_steering_, -max_steering_, max_steering_);
}

void ManualControlGui::publishThrottled() {
  const auto now = this->now();
  const double min_period = 1.0 / std::max(1.0, publish_rate_hz_);
  if ((now - last_pub_time_).seconds() < min_period) {
    return;
  }
  last_pub_time_ = now;

  ackermann_msgs::msg::AckermannDriveStamped msg;
  msg.header.stamp = now;
  msg.header.frame_id = "keyboard_gui";
  msg.drive.speed = current_speed_;
  msg.drive.steering_angle = current_steering_;
  controls_manual_pub_->publish(msg);

  std_msgs::msg::Bool override_msg;
  override_msg.data = manual_control_override_;
  manual_control_override_pub_->publish(override_msg);
}

GuiApp::GuiApp(std::shared_ptr<ManualControlGui> node, int width, int height)
    : node_(std::move(node)), width_(width), height_(height) {
  if (SDL_Init(SDL_INIT_VIDEO) != 0) {
    throw std::runtime_error(std::string("Failed to init SDL: ") + SDL_GetError());
  }
  if (TTF_Init() != 0) {
    throw std::runtime_error(std::string("Failed to init SDL_ttf: ") + TTF_GetError());
  }
  SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "1");

  window_ = SDL_CreateWindow("SUMO Manual Control", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                             width_, height_, SDL_WINDOW_SHOWN);
  if (!window_) {
    throw std::runtime_error(std::string("Failed to create window: ") + SDL_GetError());
  }

  renderer_ = SDL_CreateRenderer(window_, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
  if (!renderer_) {
    throw std::runtime_error(std::string("Failed to create renderer: ") + SDL_GetError());
  }

  font_ = TTF_OpenFont("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 14);
  if (!font_) {
    throw std::runtime_error(std::string("Could not load font DejaVuSans.ttf"));
  }

  big_font_ = TTF_OpenFont("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 22);
  if (!big_font_) {
    throw std::runtime_error(std::string("Could not load font DejaVuSans.ttf"));
  }
}

GuiApp::~GuiApp() {
  if (big_font_) TTF_CloseFont(big_font_);
  if (font_) TTF_CloseFont(font_);
  if (renderer_) SDL_DestroyRenderer(renderer_);
  if (window_) SDL_DestroyWindow(window_);
  TTF_Quit();
  SDL_Quit();
}

void GuiApp::run() {
  using clock = std::chrono::steady_clock;
  auto last = clock::now();

  bool running = true;
  while (running && rclcpp::ok()) {
    InputState input = readInput(running);
    if (input.quit) {
      running = false;
      break;
    }

    const auto now = clock::now();
    const double dt = std::chrono::duration<double>(now - last).count();
    last = now;

    node_->update(input, dt);
    rclcpp::spin_some(node_);

    renderFrame();

    SDL_Delay(1);  // Yield a tiny bit; renderer is VSYNC limited
  }
}

InputState GuiApp::readInput(bool &running) {
  InputState state;
  SDL_Event e;
  while (SDL_PollEvent(&e)) {
    if (e.type == SDL_QUIT) {
      running = false;
      state.quit = true;
    } else if (e.type == SDL_KEYDOWN && e.key.repeat == 0) {
      if (e.key.keysym.sym == SDLK_ESCAPE) {
        running = false;
        state.quit = true;
      }
      if (e.key.keysym.sym == SDLK_r) state.reset = true;
      if (e.key.keysym.sym == SDLK_SPACE) state.full_stop = true;
      if (e.key.keysym.sym == SDLK_0) state.center_steer = true;
      if (e.key.keysym.sym == SDLK_q) state.toggle_reverse = true;
      if (e.key.keysym.sym == SDLK_b) state.toggle_manual_override = true;
    }
  }

  const Uint8 *keys = SDL_GetKeyboardState(nullptr);
  state.throttle = keys[SDL_SCANCODE_W] || keys[SDL_SCANCODE_UP];
  state.brake = keys[SDL_SCANCODE_S] || keys[SDL_SCANCODE_DOWN];
  state.steer_left = keys[SDL_SCANCODE_A] || keys[SDL_SCANCODE_LEFT];
  state.steer_right = keys[SDL_SCANCODE_D] || keys[SDL_SCANCODE_RIGHT];
  state.full_stop = state.full_stop || keys[SDL_SCANCODE_SPACE];

  return state;
}

void GuiApp::renderFrame() {
  SDL_SetRenderDrawColor(renderer_, 15, 18, 22, 255);
  SDL_RenderClear(renderer_);

  drawHeader();
  drawSpeedBar();
  drawSteeringGauge();
  drawFooter();

  SDL_RenderPresent(renderer_);
}

std::string GuiApp::fmtNumber(double value, int precision) const {
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", precision, value);
  return std::string(buffer);
}

void GuiApp::drawHeader() {
  const std::string title = "SUMO Manual Control";
  drawText(title, 20, 18, {230, 230, 230, 255}, big_font_);
  drawText("W (Up): Throttle | S (Down): Brake | A (Left) / D (Right): Steer | B: Manual Override | Q: Reverse | Space: Full Stop | R: Reset | ESC: Quit",
           20, 52, {180, 180, 180, 255}, font_);
}

void GuiApp::drawSpeedBar() {
  const int bar_x = 60;
  const int bar_y = 140;
  const int bar_w = width_ - 120;
  const int bar_h = 30;

  SDL_Rect outline{bar_x, bar_y, bar_w, bar_h};
  SDL_SetRenderDrawColor(renderer_, 70, 70, 80, 255);
  SDL_RenderFillRect(renderer_, &outline);

  SDL_SetRenderDrawColor(renderer_, 110, 110, 120, 255);
  SDL_RenderDrawLine(renderer_, bar_x + bar_w / 2, bar_y, bar_x + bar_w / 2, bar_y + bar_h);

  const double range = node_->max_speed();
  const double speed = node_->current_speed();
  const double magnitude = std::min(std::fabs(speed), range);
  const int half_w = bar_w / 2;
  const int fill_w = static_cast<int>((magnitude / range) * half_w);

  SDL_Rect fill{};
  if (speed >= 0.0) {
    fill = SDL_Rect{bar_x + half_w, bar_y, fill_w, bar_h};
  } else {
    fill = SDL_Rect{bar_x + half_w - fill_w, bar_y, fill_w, bar_h};
  }

  SDL_SetRenderDrawColor(renderer_, 87, 195, 255, 255);
  SDL_RenderFillRect(renderer_, &fill);

  SDL_SetRenderDrawColor(renderer_, 255, 255, 255, 90);
  SDL_RenderDrawRect(renderer_, &outline);

  const double kmh = speed * 3.6;
  std::string label = "Speed: " + fmtNumber(speed, 1) + " m/s  (" + fmtNumber(kmh, 1) + " km/h)";
  drawText(label, bar_x, bar_y - 28, {220, 220, 220, 255}, font_);
}

void GuiApp::drawSteeringGauge() {
  const int cx = width_ / 2;
  const int cy = 330;
  const int radius = 110;

  const double angle_offset = - M_PI / 2.0;  // rotate 90° left

  SDL_Color ring{80, 90, 105, 255};
  SDL_SetRenderDrawColor(renderer_, ring.r, ring.g, ring.b, ring.a);
  for (int r = radius - 2; r <= radius; ++r) {
    for (double a = -M_PI / 1.2; a <= M_PI / 1.2; a += 0.01) {
      const double ao = a + angle_offset;
      const int x = cx + static_cast<int>(std::cos(ao) * r);
      const int y = cy + static_cast<int>(std::sin(ao) * r);
      SDL_RenderDrawPoint(renderer_, x, y);
    }
  }

  SDL_SetRenderDrawColor(renderer_, 130, 140, 150, 200);
  for (int i = -3; i <= 3; ++i) {
    const double frac = static_cast<double>(i) / 3.0;  // -1..1
    const double a = frac * (M_PI / 1.5) + angle_offset;
    const int x0 = cx + static_cast<int>(std::cos(a) * (radius - 18));
    const int y0 = cy + static_cast<int>(std::sin(a) * (radius - 18));
    const int x1 = cx + static_cast<int>(std::cos(a) * radius);
    const int y1 = cy + static_cast<int>(std::sin(a) * radius);
    SDL_RenderDrawLine(renderer_, x0, y0, x1, y1);
  }

  const double steer = node_->current_steering();
  const double max = std::max(0.1, node_->max_steering());
  const double frac = clamp(-steer / max, -1.0, 1.0);
  const double needle_angle = frac * (M_PI / 1.5) + angle_offset;
  SDL_SetRenderDrawColor(renderer_, 196, 120, 255, 255);
  const int nx = cx + static_cast<int>(std::cos(needle_angle) * (radius - 28));
  const int ny = cy + static_cast<int>(std::sin(needle_angle) * (radius - 28));
  SDL_RenderDrawLine(renderer_, cx, cy, nx, ny);

  SDL_SetRenderDrawColor(renderer_, 230, 230, 230, 255);
  SDL_Rect dot{cx - 4, cy - 4, 8, 8};
  SDL_RenderFillRect(renderer_, &dot);

  const double deg = steer * 180.0 / M_PI;
  std::string label = "Steering: " + fmtNumber(steer, 3) + " rad (" + fmtNumber(deg, 1) + " deg)";
  drawText(label, cx - 140, cy + radius + 14, {200, 200, 200, 255}, font_);
}

void GuiApp::drawFooter() {
  std::vector<std::string> lines;
  lines.emplace_back(std::string("Manual override: ") + (node_->manual_control_override_enabled() ? "ON" : "off"));
  lines.emplace_back(std::string("Reverse: ") + (node_->reverse_mode() ? "ON" : "off"));
  lines.emplace_back("Max speed: " + fmtNumber(node_->max_speed(), 1) + " m/s");
  lines.emplace_back("Max steering: " + fmtNumber(node_->max_steering(), 2) + " rad");

  int y = height_ - 120;
  for (const auto &line : lines) {
    drawText(line, 20, y, {200, 200, 200, 255}, font_);
    y += 24;
  }
}

void GuiApp::drawText(const std::string &text, int x, int y, SDL_Color color, TTF_Font *font) {
  if (!font) return;
  SdlSurface surface{TTF_RenderUTF8_Blended(font, text.c_str(), color)};
  if (!surface.ptr) return;
  SdlTexture texture{SDL_CreateTextureFromSurface(renderer_, surface.ptr)};
  if (!texture.ptr) return;

  SDL_Rect dst{x, y, surface.ptr->w, surface.ptr->h};
  SDL_RenderCopy(renderer_, texture.ptr, nullptr, &dst);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<ManualControlGui>();
    GuiApp app(node, 900, 600);
    app.run();
  } catch (const std::exception &e) {
    std::fprintf(stderr, "Manual control failed: %s\n", e.what());
  }

  rclcpp::shutdown();
  return 0;
}
