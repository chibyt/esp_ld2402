#pragma once

#include "../ld2402.h"
#include "esphome/components/binary_sensor/binary_sensor.h"

namespace esphome::ld2402 {

class LD2402BinarySensor : public LD2402Listener, public Component {
 public:
  void dump_config() override;
  void set_presence_sensor(binary_sensor::BinarySensor *bsensor) { this->presence_bsensor_ = bsensor; };
  void on_presence(bool presence) override {
    // Don't skip based on ->state: it is the filtered value, and dropping a raw edge lets a filter's pending value win.
    if (this->presence_bsensor_ != nullptr) {
      this->presence_bsensor_->publish_state(presence);
    }
  }

 protected:
  binary_sensor::BinarySensor *presence_bsensor_{nullptr};
};

}  // namespace esphome::ld2402
