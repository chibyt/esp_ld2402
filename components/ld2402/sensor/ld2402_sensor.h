#pragma once

#include "../ld2402.h"
#include "esphome/components/sensor/sensor.h"

#include <cmath>

namespace esphome::ld2402 {

class LD2402Sensor : public LD2402Listener, public Component {
 public:
  void dump_config() override;
  void set_distance_sensor(sensor::Sensor *sensor) { this->distance_sensor_ = sensor; }
  void on_distance(uint16_t distance) override {
    if (this->distance_sensor_ != nullptr) {
      // publish_state() deduplicates nothing for sensors without filters, so skip unchanged values here.
      if (!this->distance_sensor_->has_state() || this->distance_sensor_->get_raw_state() != distance) {
        this->distance_sensor_->publish_state(distance);
      }
    }
  }
  void on_presence(bool presence) override {
    // No target means no distance: show "unknown" instead of the last stale value.
    if (!presence && this->distance_sensor_ != nullptr) {
      this->distance_sensor_->publish_state(NAN);
    }
  }

 protected:
  sensor::Sensor *distance_sensor_{nullptr};
};

}  // namespace esphome::ld2402
