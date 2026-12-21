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
 * @file wifi.cpp
 * @brief WiFi manager implementation (see wifi.hpp).
 */

#include "wifi.hpp"

#include <algorithm>
#include <cctype>
#include <climits>
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_wifi.h"
#include "mdns.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace
{

/// Log tag of the WiFi manager.
constexpr char TAG[] = "wifi";

/// Event bit set while the station has an IP address.
constexpr EventBits_t CONNECTED_BIT = BIT0;

/// Notification bit that asks the manager task to open the portal.
constexpr uint32_t TASK_OPEN_PORTAL = BIT0;

/// Notification bit that asks the manager task to close the portal if nobody needs it.
constexpr uint32_t TASK_CHECK_PORTAL = BIT1;

/// Notification bit that asks the manager task to close the portal.
constexpr uint32_t TASK_CLOSE_PORTAL = BIT2;

/// Stack size of the manager task in bytes.
constexpr uint32_t TASK_STACK_SIZE = 4096;

/// Priority of the manager task.
constexpr UBaseType_t TASK_PRIORITY = 4;

/// Time between two checks of the portal while it is still needed in seconds.
constexpr uint32_t PORTAL_RECHECK_SECONDS = 60;

/// Time the portal stays open after the credentials worked, so the phone can read the result.
constexpr uint32_t PORTAL_RESULT_SECONDS = 10;

/// Channel of the access point when the station is not connected.
constexpr uint8_t AP_CHANNEL = 1;

/// Number of phones that can join the access point.
constexpr uint8_t AP_MAX_CONNECTIONS = 4;

/// Maximum number of networks of a scan.
constexpr uint16_t SCAN_MAX_RECORDS = 20;

/// Address of the access point, which is also the one of the portal.
constexpr char AP_ADDRESS[] = "192.168.4.1";

/// Namespace of the credentials in the NVS.
constexpr char NVS_NAMESPACE[] = "wifi";

/// Key of the network name in the NVS.
constexpr char NVS_KEY_SSID[] = "ssid";

/// Key of the password in the NVS.
constexpr char NVS_KEY_PASSWORD[] = "password";

/// Largest network name in bytes.
constexpr size_t MAX_SSID_LENGTH = 32;

/// Largest password in bytes.
constexpr size_t MAX_PASSWORD_LENGTH = 64;

}  // namespace

WifiManager::WifiManager(const Config & config) : config_(config)
{
}

void WifiManager::setPortalListener(std::function<void(bool)> listener)
{
  portal_listener_ = std::move(listener);
}

void WifiManager::begin()
{
  // The NVS stores the credentials and the calibration data of the WiFi driver.
  esp_err_t result = nvs_flash_init();
  if (result == ESP_ERR_NVS_NO_FREE_PAGES || result == ESP_ERR_NVS_NEW_VERSION_FOUND)
  {
    ESP_ERROR_CHECK(nvs_flash_erase());
    result = nvs_flash_init();
  }
  ESP_ERROR_CHECK(result);

  events_ = xEventGroupCreate();
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  sta_netif_ = esp_netif_create_default_wifi_sta();
  ap_netif_ = esp_netif_create_default_wifi_ap();

  uint8_t mac[6] = {};
  ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP));
  char name[40];
  std::snprintf(name, sizeof(name), "%s-%02X%02X", config_.ap_ssid_prefix, mac[4], mac[5]);
  ap_ssid_ = name;
  // Host names are case-insensitive: the lower case one is the usual form.
  std::string hostname = ap_ssid_;
  std::transform(hostname.begin(), hostname.end(), hostname.begin(),
                 [](unsigned char character)
                 {
                   return std::tolower(character);
                 });
  ESP_ERROR_CHECK(esp_netif_set_hostname(sta_netif_, hostname.c_str()));

  const wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&init_config));
  // The configuration of an interface can only be set while its mode is on.
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
  ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                             &WifiManager::eventTrampoline, this));
  ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                             &WifiManager::eventTrampoline, this));

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (loadCredentials(saved_))
    {
      has_saved_ = true;
    }
    else if (config_.default_ssid[0] != '\0')
    {
      saved_ = {config_.default_ssid, config_.default_password};
      has_saved_ = true;
    }
    if (has_saved_)
    {
      target_ = saved_;
      has_target_ = true;
      status_ = Status::CONNECTING;
      applyStationConfig(target_);
    }
  }

  const esp_timer_create_args_t timer_args = {.callback = &WifiManager::timerTrampoline,
                                              .arg = this,
                                              .dispatch_method = ESP_TIMER_TASK,
                                              .name = "portal",
                                              .skip_unhandled_events = true};
  ESP_ERROR_CHECK(esp_timer_create(&timer_args, &portal_timer_));
  xTaskCreate(&WifiManager::taskEntry, "wifi_manager", TASK_STACK_SIZE, this, TASK_PRIORITY,
              &task_);

  mdns_init();
  mdns_hostname_set(hostname.c_str());
  ESP_LOGI(TAG, "Host name: %s.local", hostname.c_str());

  configureAccessPointNetwork();
  openPortal();
  ESP_ERROR_CHECK(esp_wifi_start());
  // The default modem sleep delays every exchange up to a beacon interval (about 100 ms): the
  // reliable micro-ROS streams wait for acknowledgements and the scans arrive late and in bursts.
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
  ESP_LOGI(TAG, "Portal open: join '%s' and browse to http://%s", ap_ssid_.c_str(), AP_ADDRESS);
}

bool WifiManager::waitConnected(TickType_t timeout)
{
  const EventBits_t bits = xEventGroupWaitBits(events_, CONNECTED_BIT, pdFALSE, pdTRUE, timeout);
  return (bits & CONNECTED_BIT) != 0;
}

WifiManager::Status WifiManager::status() const
{
  return status_;
}

WifiManager::Submission WifiManager::submission() const
{
  return submission_;
}

std::string WifiManager::ipAddress() const
{
  esp_netif_ip_info_t info = {};
  if (status_ != Status::CONNECTED || esp_netif_get_ip_info(sta_netif_, &info) != ESP_OK)
  {
    return "";
  }
  char text[16];
  std::snprintf(text, sizeof(text), IPSTR, IP2STR(&info.ip));
  return text;
}

std::string WifiManager::apSsid() const
{
  return ap_ssid_;
}

bool WifiManager::portalActive() const
{
  return portal_active_;
}

std::vector<WifiManager::Network> WifiManager::scan()
{
  std::vector<Network> networks;
  uint16_t count = SCAN_MAX_RECORDS;
  wifi_ap_record_t records[SCAN_MAX_RECORDS];
  if (esp_wifi_scan_start(nullptr, true) == ESP_OK &&
      esp_wifi_scan_get_ap_records(&count, records) == ESP_OK)
  {
    // The driver sorts the records by signal strength: the first of each name is the best one.
    for (uint16_t i = 0; i < count; ++i)
    {
      const std::string ssid = reinterpret_cast<const char *>(records[i].ssid);
      const bool known = std::any_of(networks.begin(), networks.end(),
                                     [&ssid](const Network & network)
                                     {
                                       return network.ssid == ssid;
                                     });
      if (!ssid.empty() && !known)
      {
        networks.push_back({ssid, records[i].rssi, records[i].authmode != WIFI_AUTH_OPEN});
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    last_scan_ = networks;
    return networks;
  }
  ESP_LOGW(TAG, "The scan cannot run now: using the last one");
  std::lock_guard<std::mutex> lock(mutex_);
  return last_scan_;
}

bool WifiManager::setCredentials(const std::string & ssid, const std::string & password)
{
  if (ssid.empty() || ssid.size() > MAX_SSID_LENGTH || password.size() >= MAX_PASSWORD_LENGTH)
  {
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target_ = {ssid, password};
    has_target_ = true;
    pending_ = true;
    retries_ = 0;
    status_ = Status::CONNECTING;
    submission_ = Submission::TRYING;
    applyStationConfig(target_);
  }
  ESP_LOGI(TAG, "Trying the network '%s'", ssid.c_str());
  // Dropping the current link (if any) makes the new settings take effect. The driver reports
  // success even when the station was not connected, and then no disconnection event follows:
  // the connection is always started here too. A second request is rejected harmlessly.
  esp_wifi_disconnect();
  esp_wifi_connect();
  return true;
}

void WifiManager::eventTrampoline(void * arg, esp_event_base_t event_base, int32_t event_id,
                                  void * event_data)
{
  (void)event_data;
  auto * self = static_cast<WifiManager *>(arg);
  if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
  {
    bool has_target = false;
    {
      std::lock_guard<std::mutex> lock(self->mutex_);
      has_target = self->has_target_;
    }
    if (has_target)
    {
      esp_wifi_connect();
    }
  }
  else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
  {
    self->onDisconnected();
  }
  else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
  {
    self->onGotIp();
  }
}

void WifiManager::timerTrampoline(void * arg)
{
  auto * self = static_cast<WifiManager *>(arg);
  const bool force = self->force_close_.exchange(false);
  xTaskNotify(self->task_, force ? TASK_CLOSE_PORTAL : TASK_CHECK_PORTAL, eSetBits);
}

void WifiManager::taskEntry(void * arg)
{
  static_cast<WifiManager *>(arg)->run();
}

void WifiManager::run()
{
  while (true)
  {
    uint32_t bits = 0;
    xTaskNotifyWait(0, ULONG_MAX, &bits, portMAX_DELAY);
    if (bits & TASK_OPEN_PORTAL)
    {
      openPortal();
    }
    if (bits & TASK_CLOSE_PORTAL)
    {
      closePortal(true);
    }
    else if (bits & TASK_CHECK_PORTAL)
    {
      closePortal(false);
    }
  }
}

void WifiManager::onDisconnected()
{
  xEventGroupClearBits(events_, CONNECTED_BIT);
  bool connect = true;
  bool open_portal = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_target_)
    {
      return;
    }
    if (retries_ < config_.max_retry)
    {
      ++retries_;
      status_ = Status::CONNECTING;
      ESP_LOGI(TAG, "Retrying the network '%s' (%d/%d)", target_.ssid.c_str(), retries_,
               config_.max_retry);
    }
    else if (pending_)
    {
      // The new network does not work: go back to the one that did.
      ESP_LOGW(TAG, "Cannot connect to '%s'", target_.ssid.c_str());
      pending_ = false;
      submission_ = Submission::REJECTED;
      target_ = saved_;
      has_target_ = has_saved_;
      retries_ = 0;
      status_ = has_saved_ ? Status::CONNECTING : Status::IDLE;
      connect = has_saved_;
      if (has_saved_)
      {
        applyStationConfig(target_);
      }
    }
    else
    {
      // Keep trying: the router may be starting too. The portal lets the user choose another.
      status_ = Status::FAILED;
      open_portal = true;
    }
  }
  if (open_portal)
  {
    xTaskNotify(task_, TASK_OPEN_PORTAL, eSetBits);
  }
  if (connect)
  {
    esp_wifi_connect();
  }
}

void WifiManager::onGotIp()
{
  bool accepted = false;
  std::string ssid;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ssid = target_.ssid;
    retries_ = 0;
    status_ = Status::CONNECTED;
    if (pending_)
    {
      saved_ = target_;
      has_saved_ = true;
      pending_ = false;
      saveCredentials(saved_);
      submission_ = Submission::ACCEPTED;
      accepted = true;
    }
  }
  ESP_LOGI(TAG, "Connected to '%s' with the address %s", ssid.c_str(), ipAddress().c_str());
  xEventGroupSetBits(events_, CONNECTED_BIT);
  if (accepted)
  {
    force_close_ = true;
    armPortalTimer(PORTAL_RESULT_SECONDS, true);
  }
}

void WifiManager::openPortal()
{
  if (portal_active_.exchange(true))
  {
    return;
  }
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
  configureAccessPoint();
  if (portal_listener_)
  {
    portal_listener_(true);
  }
  armPortalTimer(config_.portal_seconds, false);
  ESP_LOGI(TAG, "Portal opened");
}

void WifiManager::closePortal(bool force)
{
  if (!portal_active_)
  {
    return;
  }
  // The portal stays while somebody is using it or while the robot has no network.
  if (!force && (accessPointClients() > 0 || status_ != Status::CONNECTED))
  {
    armPortalTimer(PORTAL_RECHECK_SECONDS, false);
    return;
  }
  portal_active_ = false;
  if (portal_listener_)
  {
    portal_listener_(false);
  }
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_LOGI(TAG, "Portal closed");
}

void WifiManager::armPortalTimer(uint32_t seconds, bool force)
{
  force_close_ = force;
  esp_timer_stop(portal_timer_);
  ESP_ERROR_CHECK(esp_timer_start_once(portal_timer_, static_cast<uint64_t>(seconds) * 1000000));
}

void WifiManager::applyStationConfig(const Credentials & credentials)
{
  wifi_config_t station = {};
  std::memcpy(station.sta.ssid, credentials.ssid.data(),
              std::min(credentials.ssid.size(), MAX_SSID_LENGTH));
  std::memcpy(station.sta.password, credentials.password.data(),
              std::min(credentials.password.size(), MAX_PASSWORD_LENGTH - 1));
  station.sta.threshold.authmode =
      credentials.password.empty() ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA_PSK;
  station.sta.pmf_cfg.capable = true;
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &station));
}

void WifiManager::configureAccessPoint()
{
  wifi_config_t access_point = {};
  std::memcpy(access_point.ap.ssid, ap_ssid_.data(), std::min(ap_ssid_.size(), MAX_SSID_LENGTH));
  access_point.ap.ssid_len = static_cast<uint8_t>(ap_ssid_.size());
  access_point.ap.channel = AP_CHANNEL;
  access_point.ap.max_connection = AP_MAX_CONNECTIONS;
  const size_t password_length = std::strlen(config_.ap_password);
  if (password_length == 0)
  {
    access_point.ap.authmode = WIFI_AUTH_OPEN;
  }
  else
  {
    std::memcpy(access_point.ap.password, config_.ap_password,
                std::min(password_length, MAX_PASSWORD_LENGTH - 1));
    access_point.ap.authmode = WIFI_AUTH_WPA2_PSK;
  }
  ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &access_point));
}

void WifiManager::configureAccessPointNetwork()
{
  // The phones ask this DNS server for any name and the portal answers with its own address
  // (see DnsServer). The DHCP server must offer that DNS server and the address of the portal.
  esp_netif_dns_info_t dns = {};
  dns.ip.u_addr.ip4.addr = esp_ip4addr_aton(AP_ADDRESS);
  dns.ip.type = ESP_IPADDR_TYPE_V4;
  // Value of OFFER_DNS in the DHCP server of lwIP.
  uint8_t offer_dns = 0x02;
  char portal_uri[32];
  std::snprintf(portal_uri, sizeof(portal_uri), "http://%s/", AP_ADDRESS);

  esp_netif_dhcps_stop(ap_netif_);
  esp_netif_set_dns_info(ap_netif_, ESP_NETIF_DNS_MAIN, &dns);
  esp_netif_dhcps_option(ap_netif_, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &offer_dns,
                         sizeof(offer_dns));
  esp_netif_dhcps_option(ap_netif_, ESP_NETIF_OP_SET, ESP_NETIF_CAPTIVEPORTAL_URI, portal_uri,
                         std::strlen(portal_uri));
  esp_netif_dhcps_start(ap_netif_);
}

bool WifiManager::loadCredentials(Credentials & credentials) const
{
  nvs_handle_t handle;
  if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK)
  {
    return false;
  }
  char ssid[MAX_SSID_LENGTH + 1] = {};
  char password[MAX_PASSWORD_LENGTH + 1] = {};
  size_t ssid_size = sizeof(ssid);
  size_t password_size = sizeof(password);
  const bool found = nvs_get_str(handle, NVS_KEY_SSID, ssid, &ssid_size) == ESP_OK &&
                     nvs_get_str(handle, NVS_KEY_PASSWORD, password, &password_size) == ESP_OK;
  nvs_close(handle);
  if (found && ssid[0] != '\0')
  {
    credentials = {ssid, password};
    return true;
  }
  return false;
}

void WifiManager::saveCredentials(const Credentials & credentials) const
{
  nvs_handle_t handle;
  if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK)
  {
    ESP_LOGE(TAG, "Cannot store the credentials");
    return;
  }
  const bool stored =
      nvs_set_str(handle, NVS_KEY_SSID, credentials.ssid.c_str()) == ESP_OK &&
      nvs_set_str(handle, NVS_KEY_PASSWORD, credentials.password.c_str()) == ESP_OK &&
      nvs_commit(handle) == ESP_OK;
  nvs_close(handle);
  if (!stored)
  {
    ESP_LOGE(TAG, "Cannot store the credentials");
  }
}

int WifiManager::accessPointClients() const
{
  wifi_sta_list_t clients = {};
  return esp_wifi_ap_get_sta_list(&clients) == ESP_OK ? clients.num : 0;
}
