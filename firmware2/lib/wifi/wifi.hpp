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
 * @file wifi.hpp
 * @brief WiFi manager: station with stored credentials plus a temporary access point (portal).
 */

#ifndef WIFI_HPP
#define WIFI_HPP

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

/**
 * @brief Connects the robot to a WiFi network and lets the user choose the network.
 *
 * At start it brings up its own access point next to the station. Phones that join it are sent to
 * a portal (see WebServer) where the user picks the network and types the password. The
 * credentials are stored in the NVS only once they have worked, so a wrong password never replaces
 * a working one. The access point goes away after a fixed time, but it stays (or comes back)
 * while the robot cannot connect to any network, so the robot can always be configured.
 */
class WifiManager
{
public:
  /**
   * @brief Result of the last attempt to connect the station.
   */
  enum class Status
  {
    /** @brief There are no credentials to try. */
    IDLE,
    /** @brief Trying to connect. */
    CONNECTING,
    /** @brief Connected and with an IP address. */
    CONNECTED,
    /** @brief The credentials were rejected or the network is not reachable. */
    FAILED
  };

  /**
   * @brief State of the credentials the user sent through the portal.
   */
  enum class Submission
  {
    /** @brief Nothing was sent since the start. */
    NONE,
    /** @brief The credentials are being tried. */
    TRYING,
    /** @brief The credentials worked and were stored. */
    ACCEPTED,
    /** @brief The credentials did not work and the previous ones were restored. */
    REJECTED
  };

  /**
   * @brief A network found by a scan.
   */
  struct Network
  {
    /** @brief Network name. */
    std::string ssid;
    /** @brief Signal strength in dBm. */
    int rssi;
    /** @brief True if the network needs a password. */
    bool secure;
  };

  /**
   * @brief Settings of the manager.
   */
  struct Config
  {
    /** @brief Network used when nothing is stored in the NVS (empty for none). */
    const char * default_ssid;
    /** @brief Password of the default network. */
    const char * default_password;
    /** @brief Failed attempts before the portal is opened (and a new network is discarded). */
    int max_retry;
    /** @brief Time the portal stays open after the start in seconds. */
    uint32_t portal_seconds;
    /**
     * @brief Prefix of the name of the access point. The last bytes of the MAC are appended.
     *
     * The host name of the robot is the same name in lower case (for example ``minibot-1219``).
     */
    const char * ap_ssid_prefix;
    /** @brief Password of the access point (empty for an open network). */
    const char * ap_password;
  };

  /**
   * @brief Stores the configuration. Nothing is started until begin().
   *
   * @param config Settings of the manager.
   */
  explicit WifiManager(const Config & config);

  WifiManager(const WifiManager &) = delete;
  WifiManager & operator=(const WifiManager &) = delete;
  WifiManager(WifiManager &&) = delete;
  WifiManager & operator=(WifiManager &&) = delete;

  /**
   * @brief Sets the function called when the portal opens (true) or closes (false).
   *
   * @param listener Function to call. Set it before begin().
   */
  void setPortalListener(std::function<void(bool)> listener);

  /**
   * @brief Starts the WiFi, the portal and the connection to the stored network.
   *
   * It does not wait for the connection: use waitConnected().
   */
  void begin();

  /**
   * @brief Blocks until the station has an IP address.
   *
   * @param timeout Maximum time to wait in ticks.
   * @return True if the station is connected.
   */
  bool waitConnected(TickType_t timeout);

  /**
   * @brief State of the station.
   *
   * @return The current status.
   */
  Status status() const;

  /**
   * @brief State of the credentials sent through the portal.
   *
   * @return The current state.
   */
  Submission submission() const;

  /**
   * @brief IP address of the station.
   *
   * @return The address as text, or an empty string if the station is not connected.
   */
  std::string ipAddress() const;

  /**
   * @brief Name of the access point.
   *
   * @return The name, for example Minibot-1A2B.
   */
  std::string apSsid() const;

  /**
   * @brief Tells if the access point is on.
   *
   * @return True while the portal is open.
   */
  bool portalActive() const;

  /**
   * @brief Looks for the networks around the robot. It takes a couple of seconds.
   *
   * @return The networks, strongest first and without repetitions. If the scan cannot run now, the
   *         result of the last one.
   */
  std::vector<Network> scan();

  /**
   * @brief Tries a new network. It is stored if it works.
   *
   * @param ssid Network name.
   * @param password Network password (empty for an open network).
   * @return False if the name is empty or too long. True if the attempt started.
   */
  bool setCredentials(const std::string & ssid, const std::string & password);

private:
  /**
   * @brief Network name and password.
   */
  struct Credentials
  {
    /** @brief Network name. */
    std::string ssid;
    /** @brief Network password. */
    std::string password;
  };

  /**
   * @brief Forwards an event of the WiFi or IP event loops to the instance.
   *
   * @param arg The WifiManager.
   * @param event_base WIFI_EVENT or IP_EVENT.
   * @param event_id Event identifier.
   * @param event_data Event payload.
   */
  static void eventTrampoline(void * arg, esp_event_base_t event_base, int32_t event_id,
                              void * event_data);

  /**
   * @brief Forwards the expiration of the portal timer to the manager task.
   *
   * @param arg The WifiManager.
   */
  static void timerTrampoline(void * arg);

  /**
   * @brief Entry point of the manager task.
   *
   * @param arg The WifiManager.
   */
  static void taskEntry(void * arg);

  /**
   * @brief Loop of the manager task, which changes the WiFi mode out of the event callbacks.
   */
  void run();

  /**
   * @brief Handles the end of the connection of the station.
   */
  void onDisconnected();

  /**
   * @brief Handles the IP address of the station.
   */
  void onGotIp();

  /**
   * @brief Turns the access point on and starts the timer that closes it.
   */
  void openPortal();

  /**
   * @brief Turns the access point off if nobody needs it.
   *
   * @param force Close it even if a phone is connected or the station is not.
   */
  void closePortal(bool force);

  /**
   * @brief Starts the timer that checks if the portal can be closed.
   *
   * @param seconds Time to wait.
   * @param force True if the portal must be closed when the timer expires.
   */
  void armPortalTimer(uint32_t seconds, bool force);

  /**
   * @brief Sets the network the station connects to.
   *
   * @param credentials Network name and password.
   */
  void applyStationConfig(const Credentials & credentials);

  /**
   * @brief Sets the name, channel and security of the access point.
   */
  void configureAccessPoint();

  /**
   * @brief Makes the DHCP server of the access point advertise the portal.
   */
  void configureAccessPointNetwork();

  /**
   * @brief Reads the stored credentials.
   *
   * @param credentials Receives them.
   * @return True if there were credentials in the NVS.
   */
  bool loadCredentials(Credentials & credentials) const;

  /**
   * @brief Stores credentials in the NVS.
   *
   * @param credentials Network name and password.
   */
  void saveCredentials(const Credentials & credentials) const;

  /**
   * @brief Number of phones connected to the access point.
   *
   * @return The number of stations.
   */
  int accessPointClients() const;

  /** @brief Settings. */
  Config config_;
  /** @brief Function called when the portal opens or closes. */
  std::function<void(bool)> portal_listener_;
  /** @brief Name of the access point. */
  std::string ap_ssid_;
  /** @brief Network interface of the station. */
  esp_netif_t * sta_netif_ = nullptr;
  /** @brief Network interface of the access point. */
  esp_netif_t * ap_netif_ = nullptr;
  /** @brief Event group that tells when the station has an IP address. */
  EventGroupHandle_t events_ = nullptr;
  /** @brief Task that changes the WiFi mode. */
  TaskHandle_t task_ = nullptr;
  /** @brief Timer that closes the portal. */
  esp_timer_handle_t portal_timer_ = nullptr;

  /** @brief Protects the credentials and the counters below. */
  mutable std::mutex mutex_;
  /** @brief Network the station is trying or is connected to. */
  Credentials target_;
  /** @brief Last network that worked, restored if a new one fails. */
  Credentials saved_;
  /** @brief True if target_ has a network. */
  bool has_target_ = false;
  /** @brief True if saved_ has a network. */
  bool has_saved_ = false;
  /** @brief True while target_ comes from the portal and has not worked yet. */
  bool pending_ = false;
  /** @brief Failed attempts in a row. */
  int retries_ = 0;

  /** @brief State of the station. */
  std::atomic<Status> status_{Status::IDLE};
  /** @brief State of the credentials of the portal. */
  std::atomic<Submission> submission_{Submission::NONE};
  /** @brief True while the access point is on. */
  std::atomic<bool> portal_active_{false};
  /** @brief True if the next expiration of the timer closes the portal whatever happens. */
  std::atomic<bool> force_close_{false};
  /** @brief Networks of the last scan. */
  std::vector<Network> last_scan_;
};

#endif  // WIFI_HPP
