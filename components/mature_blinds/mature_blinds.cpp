#include <algorithm>
#include <cmath>
#include <cinttypes>

#include "mature_blinds.h"
#include "esphome/core/log.h"

namespace esphome {
namespace mature_blinds {
using namespace esphome::cover;
using namespace esphome::esphome_serial;

static const char *const TAG = "mature_blinds";
static constexpr uint32_t HOMING_DIAG_DELAY_MS = 1000;
static constexpr int32_t UNKNOWN_POSITION = -1;
FastAccelStepperEngine *MatureBlinds::engine_ = nullptr;

void IRAM_ATTR MatureBlinds::diag_isr_(MatureBlinds *arg) {
  if (arg->stall_detected_.load(std::memory_order_relaxed))
    return;
  arg->stepper_->forceStopAndNewPosition(-arg->homing_gap_);
  arg->stall_detected_.store(true, std::memory_order_release);
}

void MatureBlinds::setup() {
  diag_pin_->setup();
  if (!init_driver_() || !init_stepper_()) {
    this->mark_failed();
    return;
  }

  // Keep reading the original cover preference until this firmware has saved its own checkpoint.
  position_pref_ = this->make_entity_preference<int32_t>(1, true);
  int32_t steps = UNKNOWN_POSITION;
  if (!position_pref_.load(&steps)) {
    auto restore = this->restore_state_();
    if (restore.has_value() && std::isfinite(restore->position) &&
        restore->position >= COVER_CLOSED && restore->position <= COVER_OPEN) {
      steps = std::lround((1.0 - restore->position) * full_distance_);
    }
  }
  calibrated_ = steps >= 0 && steps <= full_distance_;
  if (calibrated_) {
    stepper_->setCurrentPosition(steps);
    this->position = COVER_OPEN - static_cast<float>(steps) / full_distance_;
  } else {
    ESP_LOGW(TAG, "Position unknown. Run homing to enable absolute positioning");
  }
  setup_done_ = true;
}

void MatureBlinds::loop() {
  const uint32_t now = millis();
  switch (motion_) {
    case Motion::IDLE:
      return;
    case Motion::HOMING_SEEK:
    case Motion::HOMING_BACKOFF:
      update_homing_(now - homing_started_);
      return;
    case Motion::MOVING:
    case Motion::STOPPING:
      if (!stepper_->isRunning()) {
        finish_motion_();
      } else if (calibrated_ && now - last_publish_time_ >= 1000) {
        last_publish_time_ = now;
        publish_position_();
      }
      return;
  }
}

void MatureBlinds::dump_config() {
  ESP_LOGCONFIG(TAG, "Mature Blinds (%s):", LOG_STR_ARG(this->get_log_name()));
  if (en_pin_)
    ESP_LOGCONFIG(TAG, "  en_pin: %d", *en_pin_);
  ESP_LOGCONFIG(TAG, "  dir_pin: %d", dir_pin_);
  ESP_LOGCONFIG(TAG, "  step_pin: %d", step_pin_);
  ESP_LOGCONFIG(TAG, "  diag_pin: %d", diag_pin_->get_pin());
  ESP_LOGCONFIG(TAG, "  address: %d", address_);
  ESP_LOGCONFIG(TAG, "  r_sense: %.3f", r_sense_);
  ESP_LOGCONFIG(TAG, "  rms_current: %u", rms_current_);
  ESP_LOGCONFIG(TAG, "  hold_current: %u%s", hold_current_, hold_current_ == 0 ? " (windings shorted at standstill)" : "");
  ESP_LOGCONFIG(TAG, "  acceleration: %" PRId32, acceleration_);
  ESP_LOGCONFIG(TAG, "  speed_in_us: %" PRIu32, speed_);
  ESP_LOGCONFIG(TAG, "  stall_value: %u", stall_value_);
  ESP_LOGCONFIG(TAG, "  homing_timeout: %" PRIu32 " ms", homing_timeout_);
  ESP_LOGCONFIG(TAG, "  setup: %d", setup_done_);
}

float MatureBlinds::get_setup_priority() const { return setup_priority::DATA; }

cover::CoverTraits MatureBlinds::get_traits() {
  auto traits = CoverTraits();
  traits.set_is_assumed_state(true);
  traits.set_supports_position(true);
  traits.set_supports_tilt(false);
  traits.set_supports_stop(true);
  traits.set_supports_toggle(false);
  return traits;
}

void MatureBlinds::home() {
  if (!setup_done_ || motion_ != Motion::IDLE) {
    ESP_LOGW(TAG, "Homing requires an initialized, idle motor");
    return;
  }

  // A reset during homing must not restore a position from before calibration.
  if (!position_pref_.save(&UNKNOWN_POSITION) || !global_preferences->sync()) {
    ESP_LOGE(TAG, "Could not invalidate the saved position. Homing cancelled");
    return;
  }

  calibrated_ = false;
  motion_ = Motion::HOMING_SEEK;
  homing_started_ = millis();
  stall_detected_.store(false, std::memory_order_relaxed);
  this->current_operation = COVER_OPERATION_OPENING;
  on_before_start_callback_.call();
  if (motion_ != Motion::HOMING_SEEK)
    return;

  stepper_->setCurrentPosition(0);
  stepper_->setCurrentPosition(full_distance_ + homing_gap_);
  if (stepper_->setSpeedInUs(speed_ * 2) != 0 || stepper_->moveTo(0) != MOVE_OK) {
    fail_homing_("driver rejected the seek move");
    return;
  }
  this->publish_state(false);
}

void MatureBlinds::move_down(int32_t value) {
  if (!setup_done_ || value == 0)
    return;

  const bool start_jog = !calibrated_ && motion_ == Motion::IDLE;
  const auto steps = start_jog ? 0 : stepper_->getCurrentPosition();
  const auto base = motion_ == Motion::MOVING ? target_steps_ : steps;
  const int64_t target = static_cast<int64_t>(base) + value;
  if (calibrated_ && (target < 0 || target > full_distance_)) {
    ESP_LOGW(TAG, "Relative move would exceed the calibrated travel");
    return;
  }
  if (std::abs(target) > INT32_MAX || std::abs(target - steps) > INT32_MAX) {
    ESP_LOGW(TAG, "Relative move exceeds the step counter range");
    return;
  }
  if (start_jog)
    stepper_->setCurrentPosition(0);

  move_to_(static_cast<int32_t>(target));
}

void MatureBlinds::control(const CoverCall &call) {
  if (!setup_done_)
    return;

  if (call.get_stop()) {
    stop_motion_();
  } else if (call.get_position().has_value()) {
    if (!calibrated_) {
      ESP_LOGW(TAG, "Run homing before commanding an absolute position");
      return;
    }
    const float target = *call.get_position();
    if (std::isfinite(target) && target >= COVER_CLOSED && target <= COVER_OPEN)
      move_to_(std::lround((1.0 - target) * full_distance_));
  }
}

void MatureBlinds::move_to_(int32_t target) {
  if (motion_ != Motion::IDLE && motion_ != Motion::MOVING) {
    ESP_LOGW(TAG, "Move unavailable while stopping or homing");
    return;
  }

  const auto steps = stepper_->getCurrentPosition();
  if (motion_ == Motion::IDLE) {
    if (target == steps)
      return;
    target_steps_ = steps;
    motion_ = Motion::MOVING;
    this->current_operation = target > steps ? COVER_OPERATION_CLOSING : COVER_OPERATION_OPENING;
    on_before_start_callback_.call();
    if (motion_ != Motion::MOVING)
      return;
  }

  const auto result = stepper_->moveTo(target);
  if (result != MOVE_OK) {
    ESP_LOGW(TAG, "Move rejected by stepper (error %d)", static_cast<int>(result));
    if (!stepper_->isRunning())
      finish_motion_();
    return;
  }
  if (target != steps)
    this->current_operation = target > steps ? COVER_OPERATION_CLOSING : COVER_OPERATION_OPENING;
  target_steps_ = target;
  last_publish_time_ = millis();
  if (calibrated_) {
    publish_position_();
  } else {
    this->publish_state(false);
  }
}

void MatureBlinds::publish_position_() {
  this->position = COVER_OPEN - static_cast<float>(stepper_->getCurrentPosition()) / full_distance_;
  this->publish_state(false);
}

void MatureBlinds::finish_motion_() {
  motion_ = Motion::IDLE;
  this->current_operation = COVER_OPERATION_IDLE;
  if (calibrated_) {
    const int32_t steps = std::clamp(stepper_->getCurrentPosition(), int32_t{0}, full_distance_);
    if (!position_pref_.save(&steps))
      ESP_LOGW(TAG, "Could not save the cover position");
    publish_position_();
  } else {
    this->publish_state(false);
  }
  on_after_stop_callback_.call();
}

void MatureBlinds::stop_motion_() {
  if (motion_ == Motion::IDLE || motion_ == Motion::STOPPING)
    return;

  const bool homing = motion_ == Motion::HOMING_SEEK || motion_ == Motion::HOMING_BACKOFF;
  detach_diag_();
  stepper_->forceStop();
  if (homing)
    stepper_->setSpeedInUs(speed_);
  motion_ = Motion::STOPPING;
}

void MatureBlinds::update_homing_(uint32_t elapsed) {
  if (elapsed >= homing_timeout_) {
    fail_homing_("timeout");
    return;
  }

  if (motion_ == Motion::HOMING_BACKOFF) {
    if (!stepper_->isRunning()) {
      if (stepper_->getCurrentPosition() != 0) {
        fail_homing_("backoff ended before reaching the reference position");
        return;
      }
      calibrated_ = true;
      finish_motion_();
    }
    return;
  }

  if (stall_detected_.load(std::memory_order_acquire)) {
    detach_diag_();
    if (stepper_->isRunning())
      return;

    motion_ = Motion::HOMING_BACKOFF;
    this->current_operation = COVER_OPERATION_CLOSING;
    if (stepper_->setSpeedInUs(speed_) != 0 || stepper_->moveTo(0) != MOVE_OK) {
      fail_homing_("driver rejected the backoff move");
      return;
    }
    this->publish_state(false);
  } else if (!stepper_->isRunning()) {
    // An edge may have stopped the motor between the two checks above.
    if (!stall_detected_.load(std::memory_order_acquire))
      fail_homing_("travel limit reached without a DIAG signal");
  } else if (!diag_attached_ && elapsed >= HOMING_DIAG_DELAY_MS) {
    if (diag_pin_->digital_read()) {
      fail_homing_("DIAG already active before stall detection was armed");
      return;
    }
    diag_pin_->attach_interrupt(this->diag_isr_, this, gpio::InterruptType::INTERRUPT_RISING_EDGE);
    diag_attached_ = true;
  }
}

void MatureBlinds::detach_diag_() {
  if (diag_attached_) {
    diag_pin_->detach_interrupt();
    diag_attached_ = false;
  }
}

void MatureBlinds::fail_homing_(const char *reason) {
  ESP_LOGW(TAG, "Homing failed: %s", reason);
  stop_motion_();
}

bool MatureBlinds::init_driver_() {
  auto *serial = new EsphomeSerial(this);
  driver_ = new TMC2209Stepper(serial, this->r_sense_, this->address_);
  driver_->begin();
  if (driver_->version() != 0x21) {
    ESP_LOGE(TAG, "TMC2209 did not respond on UART address %u", address_);
    return false;
  }
  const auto writes_before = driver_->IFCNT();

  driver_->toff(2);
  driver_->blank_time(24);
  driver_->microsteps(32);
  driver_->pwm_autoscale(true);
  driver_->TCOOLTHRS(0xFFFFF);
  driver_->SGTHRS(stall_value_);

  if (hold_current_ == 0) {
    // IHOLD = 0 is required for FREEWHEEL to take effect at standstill.
    // Short the coils via the low-side drivers for passive braking instead
    // of leaving them open (which would let the cover free-fall).
    driver_->rms_current(rms_current_, 0.0f);
    driver_->freewheel(2);
  } else {
    driver_->rms_current(rms_current_, std::min(hold_current_, rms_current_) / (float) rms_current_);
    driver_->freewheel(0);
  }

  if (driver_->IFCNT() == writes_before) {
    ESP_LOGE(TAG, "TMC2209 did not acknowledge configuration writes");
    return false;
  }
  return true;
}

bool MatureBlinds::init_stepper_() {
  if (!MatureBlinds::engine_) {
    MatureBlinds::engine_ = new FastAccelStepperEngine();
    MatureBlinds::engine_->init();
  }

  stepper_ = MatureBlinds::engine_->stepperConnectToPin(step_pin_);
  if (stepper_ == nullptr) {
    ESP_LOGE(TAG, "Could not allocate step output on GPIO %u", step_pin_);
    return false;
  }
  stepper_->setDirectionPin(dir_pin_, !invert_rotation_);
  if (stepper_->setSpeedInUs(speed_) != 0 || stepper_->setAcceleration(acceleration_) != 0) {
    ESP_LOGE(TAG, "Invalid stepper speed or acceleration");
    return false;
  }

  if (en_pin_) {
    stepper_->setEnablePin(*en_pin_);
    stepper_->setAutoEnable(true);
  }
  return true;
}

}  // namespace mature_blinds
}  // namespace esphome
