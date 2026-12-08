/**
 * @file main.cpp
 * @brief ESP32 entrypoint: serial bytes in and out. The logic is in lib/uet_amr_gateway (the Jetson
 *        link) and hover_motor_base (the hoverboard controller).
 *
 * UART0 carries link frames only: do not print anything on it.
 */

#include <Arduino.h>
#include <HardwareSerial.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

#include <algorithm>
#include <cstdint>

#include "hover_motor_base.hpp"
#include "uet_amr_gateway/gateway.hpp"

namespace {

constexpr int kPowerPin = 23;
constexpr int kLedPin = 2;
constexpr int kTrigPin = 22;

// If loop() stops running, the ESP32 restarts. The hoverboard then stops by itself, after the
// STM32's own serial timeout.
constexpr std::uint32_t kWatchdogMs = 1000;

// After a watchdog or panic restart the hoverboard is still on, and the power pulse below is a long
// button press, which switches it off.
bool restarted_by_fault() {
  switch (esp_reset_reason()) {
    case ESP_RST_TASK_WDT:
    case ESP_RST_INT_WDT:
    case ESP_RST_WDT:
    case ESP_RST_PANIC:
      return true;
    default:
      return false;
  }
}

HardwareSerial HoverSerial(1);

class HoverUart : public uet_amr_fw::ByteStream {
 public:
  std::size_t read(std::uint8_t* data, std::size_t max_length) override {
    const std::size_t count =
        std::min(static_cast<std::size_t>(HoverSerial.available()), max_length);
    return count > 0 ? HoverSerial.readBytes(data, count) : 0;
  }
  void write(const std::uint8_t* data, std::size_t length) override {
    HoverSerial.write(data, length);
  }
};

HoverUart hover_uart;
uet_amr_fw::HoverMotorBase motor_base(hover_uart);
uet_amr_gateway::Gateway gateway(motor_base);
bool led_on = false;

}  // namespace

void setup() {
  Serial.setRxBufferSize(1024);  // must come before begin()
  Serial.setTxBufferSize(256);
  Serial.begin(uet_amr::config::kBaudRate);

  HoverSerial.setRxBufferSize(512);
  HoverSerial.setTxBufferSize(256);
  HoverSerial.begin(uet_amr_fw::kHoverBaudRate, SERIAL_8N1, uet_amr_fw::kHoverRxPin,
                    uet_amr_fw::kHoverTxPin);

  pinMode(kTrigPin, OUTPUT);
  pinMode(kLedPin, OUTPUT);
  digitalWrite(kTrigPin, LOW);
  digitalWrite(kLedPin, LOW);

  if (!restarted_by_fault()) {
    pinMode(kPowerPin, OUTPUT);
    digitalWrite(kPowerPin, HIGH);
    delay(2000);
    pinMode(kPowerPin, INPUT);
  }

  // After the power pulse: its delay is longer than the timeout. Only the loop task is watched
  // (loop() never lets the idle task of its core run).
  esp_task_wdt_config_t watchdog = {};
  watchdog.timeout_ms = kWatchdogMs;
  watchdog.idle_core_mask = 1u << 0;
  watchdog.trigger_panic = true;
  esp_task_wdt_reconfigure(&watchdog);
  enableLoopWDT();
}

void loop() {
  std::uint8_t bytes[64];
  while (Serial.available() > 0) {
    const std::size_t count = std::min(static_cast<std::size_t>(Serial.available()), sizeof(bytes));
    const std::size_t read = Serial.readBytes(bytes, count);
    if (read > 0) {
      gateway.receive(bytes, read, static_cast<std::uint32_t>(micros()));
    }
  }

  // Sample the clock after receiving, so it is never earlier than the bytes' arrival.
  const std::uint32_t now_us = static_cast<std::uint32_t>(micros());
  uet_amr::Wire feedback;
  if (gateway.step(now_us, feedback)) {
    Serial.write(feedback.data(), feedback.size());
  }

  const bool commands_arriving = gateway.command_fresh();
  if (commands_arriving != led_on) {
    digitalWrite(kLedPin, commands_arriving ? HIGH : LOW);
    led_on = commands_arriving;
  }
}
