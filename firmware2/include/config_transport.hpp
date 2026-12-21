// Copyright (c) 2026 Alberto J. Tudela Roldán
// Copyright (c) 2026 Grupo Avispa, DTE, Universidad de Málaga
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * @file config_transport.hpp
 * @brief Transport and network configuration for micro-ROS WiFi communication.
 *
 * The WiFi network is normally chosen from the portal that the robot opens at start. Defaults, the
 * micro-ROS Agent address and the firmware update password are defined here and used directly by
 * the firmware (see main.cpp), instead of the ESP-IDF menuconfig.
 *
 * @warning Do not commit real credentials to public repositories.
 */

#ifndef CONFIG_TRANSPORT_HPP
#define CONFIG_TRANSPORT_HPP

#include <cstdint>

/**
 * @defgroup TransportConfig WiFi and micro-ROS Agent configuration
 * @{
 */

/// WiFi network used when no network was stored from the portal. Empty means none.
///
/// The portal (see below) is the normal way to choose the network: what the user types there is
/// stored in the flash and wins over these values.
static constexpr char WIFI_SSID[] = "";

/// Password of the default WiFi network (WPA/WPA2).
static constexpr char WIFI_PASSWORD[] = "";

/// Failed connection attempts before the portal is opened again.
static constexpr int WIFI_MAXIMUM_RETRY = 10;

/// Host name of the robot. The firmware answers to \c minibot.local through mDNS.
static constexpr char HOSTNAME[] = "minibot";

/// Prefix of the name of the access point of the portal. The last bytes of the MAC are appended.
static constexpr char PORTAL_SSID_PREFIX[] = "Minibot";

/// Password of the access point of the portal. Empty means an open network, as portals usually are.
static constexpr char PORTAL_PASSWORD[] = "";

/// Time the access point stays on after the start, in seconds.
///
/// It is extended while a phone is connected, and it stays on while the robot has no network.
static constexpr uint32_t PORTAL_DURATION_S = 60;

/// Address of the robot in its own access point.
static constexpr char PORTAL_ADDRESS[] = "192.168.4.1";

/// User of the firmware update (\c POST /update). See docs/ota.md.
static constexpr char UPDATE_USER[] = "minibot";

/// Password of the firmware update. Change it: anybody in the network with it can flash the robot.
static constexpr char UPDATE_PASSWORD[] = "minibot";

/// Find the micro-ROS Agent by multicast discovery. If false, or if no Agent answers,
/// the static AGENT_IP and AGENT_PORT below are used.
static constexpr bool AGENT_DISCOVERY = true;

/// IP address of the micro-ROS Agent (dotted-decimal string), used when discovery is off or fails.
static constexpr char AGENT_IP[] = "192.168.0.0";

/// UDP port of the micro-ROS Agent (string, as required by the micro-ROS API).
static constexpr char AGENT_PORT[] = "9999";

/** @} */

#endif // CONFIG_TRANSPORT_HPP
