/**
 * @file config.hpp
 * @brief The robot's shared settings. GENERATED from common/config.yaml: do not edit.
 *
 * Change a number in common/config.yaml and run common/tools/gen_config.py.
 */

#ifndef UET_AMR_PROTOCOL__CONFIG_HPP_
#define UET_AMR_PROTOCOL__CONFIG_HPP_

namespace uet_amr {
namespace config {

// Metres.
inline constexpr double kWheelRadiusM = 0.08255;

// Metres, between the two wheels.
inline constexpr double kWheelSeparationM = 0.45;

// Hall ticks per wheel revolution.
inline constexpr int kTicksPerRev = 90;

// Jetson <-> ESP32 serial link.
inline constexpr int kBaudRate = 460800;

}  // namespace config
}  // namespace uet_amr

#endif  // UET_AMR_PROTOCOL__CONFIG_HPP_
