/**
 * @file main.cpp
 * @brief ESP32 hardware interface entrypoint bridging Jetson (ROS 2) and Hoverboard STM32.
 */

#include <Arduino.h>
#include <HardwareSerial.h>

#include <algorithm>
#include <cstdint>

#include "bridge.hpp"

namespace {

constexpr int kPowerPin = 23;
constexpr int kLedPin = 2;
constexpr int kTrigPin = 22;

constexpr std::size_t kRxChunkSize = 64;

HardwareSerial HoverSerial(1);
uet_amr_fw::HardwareBridge bridge;
bool led_on = false;

}  // namespace

void setup() {
  Serial.setRxBufferSize(512);
  Serial.setTxBufferSize(256);
  Serial.begin(uet_amr::config::kBaudRate);

  HoverSerial.setRxBufferSize(512);
  HoverSerial.setTxBufferSize(256);
  HoverSerial.begin(uet_amr_fw::kHoverBaudRate, SERIAL_8N1, uet_amr_fw::kHoverRxPin,
                    uet_amr_fw::kHoverTxPin);

  pinMode(kPowerPin, OUTPUT);
  pinMode(kTrigPin, OUTPUT);
  pinMode(kLedPin, OUTPUT);

  digitalWrite(kTrigPin, LOW);
  digitalWrite(kLedPin, LOW);
  digitalWrite(kPowerPin, HIGH);
  delay(2000);
  pinMode(kPowerPin, INPUT);
}

void loop() {
  std::uint8_t rx_buf[kRxChunkSize];

  while (HoverSerial.available() > 0) {
    const std::size_t to_read =
        std::min(static_cast<std::size_t>(HoverSerial.available()), kRxChunkSize);
    const std::size_t n = HoverSerial.readBytes(rx_buf, to_read);
    if (n > 0) {
      bridge.on_hover_bytes(rx_buf, n, static_cast<std::uint32_t>(micros()));
    }
  }

  while (Serial.available() > 0) {
    const std::size_t to_read =
        std::min(static_cast<std::size_t>(Serial.available()), kRxChunkSize);
    const std::size_t n = Serial.readBytes(rx_buf, to_read);
    if (n > 0) {
      bridge.on_ros_bytes(rx_buf, n, static_cast<std::uint32_t>(micros()));
    }
  }

  // Sample after RX so tx_now_us is never earlier than rx timestamps.
  const std::uint32_t tx_now_us = static_cast<std::uint32_t>(micros());

  uet_amr_fw::HoverCommandWire hover_wire{};
  if (bridge.poll_hover_tx(tx_now_us, hover_wire)) {
    HoverSerial.write(hover_wire.data(), hover_wire.size());
  }

  uet_amr::Wire ros_wire{};
  if (bridge.poll_ros_feedback(tx_now_us, ros_wire)) {
    Serial.write(ros_wire.data(), ros_wire.size());
  }

  const bool ros_active = bridge.is_ros_active(tx_now_us);
  if (ros_active != led_on) {
    digitalWrite(kLedPin, ros_active ? HIGH : LOW);
    led_on = ros_active;
  }
}
