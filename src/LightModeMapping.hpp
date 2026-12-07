#pragma once

#include <array>
#include <cstdint>
#include <sensorring/device/light/LightMode.hpp>
#include <stdexcept>

namespace eduart::sensorring {

inline device::LightMode lightModeFromParameter(std::int64_t value) {
  constexpr std::array modes{
    device::LightMode::Off,
    device::LightMode::Dimmed,
    device::LightMode::HighBeam,
    device::LightMode::FlashAll,
    device::LightMode::FlashLeft,
    device::LightMode::FlashRight,
    device::LightMode::Pulsation,
    device::LightMode::Rotation,
    device::LightMode::Running,
    device::LightMode::MapDistance,
    device::LightMode::FixedColor,
    device::LightMode::PulsationColor,
  };
  if (value < 0 || static_cast<std::uint64_t>(value) >= modes.size()) {
    throw std::runtime_error("Light mode is out of range! Expected values in [0, 11].");
  }
  return modes[static_cast<std::size_t>(value)];
}

} // namespace eduart::sensorring
