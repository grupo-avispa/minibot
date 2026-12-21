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
 * @file web_server.hpp
 * @brief HTTP server of the robot: WiFi portal and firmware update.
 */

#ifndef WEB_SERVER_HPP
#define WEB_SERVER_HPP

#include <functional>
#include <string>

#include "dns_server.hpp"
#include "esp_http_server.h"
#include "wifi.hpp"

/**
 * @brief Serves the page where the user chooses the WiFi network and the firmware update.
 *
 * The portal routes only answer while the access point is on. The update route
 * (`POST /update`) always answers and asks for a user and a password.
 */
class WebServer
{
public:
  /**
   * @brief Settings of the server.
   */
  struct Config
  {
    /** @brief User of the firmware update. */
    const char * update_user;
    /** @brief Password of the firmware update. */
    const char * update_password;
    /** @brief Address of the portal, used to redirect the phones. */
    const char * portal_address;
  };

  /**
   * @brief Stores the configuration. Nothing is started until start().
   *
   * @param wifi WiFi manager, used by the portal.
   * @param config Settings of the server.
   */
  WebServer(WifiManager & wifi, const Config & config);

  /**
   * @brief Stops the server.
   */
  ~WebServer();

  WebServer(const WebServer &) = delete;
  WebServer & operator=(const WebServer &) = delete;
  WebServer(WebServer &&) = delete;
  WebServer & operator=(WebServer &&) = delete;

  /**
   * @brief Starts the HTTP server on the port 80.
   *
   * @return True if the server is running.
   */
  bool start();

  /**
   * @brief Starts or stops the DNS server of the portal.
   *
   * @param active True while the access point is on.
   */
  void setPortalActive(bool active);

  /**
   * @brief Sets the function called before the firmware is written, to leave the robot safe.
   *
   * @param callback Function to call.
   */
  void setBeforeUpdate(std::function<void()> callback);

  /**
   * @brief Sets the function that returns extra text for the "diagnostics" field of `/info`.
   *
   * @param provider Function to call on every request.
   */
  void setDiagnostics(std::function<std::string()> provider);

private:
  /**
   * @brief Sends the page of the portal.
   *
   * @param request The request.
   * @return ESP_OK if the answer was sent.
   */
  static esp_err_t handleIndex(httpd_req_t * request);

  /**
   * @brief Sends the networks around the robot as JSON.
   *
   * @param request The request.
   * @return ESP_OK if the answer was sent.
   */
  static esp_err_t handleScan(httpd_req_t * request);

  /**
   * @brief Receives the network and the password as JSON and tries them.
   *
   * @param request The request.
   * @return ESP_OK if the answer was sent.
   */
  static esp_err_t handleSave(httpd_req_t * request);

  /**
   * @brief Sends the state of the connection as JSON.
   *
   * @param request The request.
   * @return ESP_OK if the answer was sent.
   */
  static esp_err_t handleStatus(httpd_req_t * request);

  /**
   * @brief Receives a firmware image and installs it in the next update partition.
   *
   * @param request The request.
   * @return ESP_OK if the answer was sent.
   */
  static esp_err_t handleUpdate(httpd_req_t * request);

  /**
   * @brief Sends the version of the firmware and the partition it runs from as JSON.
   *
   * @param request The request.
   * @return ESP_OK if the answer was sent.
   */
  static esp_err_t handleInfo(httpd_req_t * request);

  /**
   * @brief Redirects the unknown pages to the portal, as the phones expect.
   *
   * @param request The request.
   * @param error Error that the server was going to send.
   * @return ESP_OK if the answer was sent.
   */
  static esp_err_t handleNotFound(httpd_req_t * request, httpd_err_code_t error);

  /**
   * @brief Checks the user and the password of a request.
   *
   * @param request The request.
   * @return True if they are right. Otherwise the 401 answer was sent.
   */
  bool authorize(httpd_req_t * request) const;

  /**
   * @brief Sends a JSON text.
   *
   * @param request The request.
   * @param json The text.
   * @return ESP_OK if the answer was sent.
   */
  static esp_err_t sendJson(httpd_req_t * request, const std::string & json);

  /**
   * @brief Registers a route.
   *
   * @param uri Path of the route.
   * @param method HTTP method.
   * @param handler Function that answers.
   */
  void addRoute(const char * uri, httpd_method_t method, esp_err_t (*handler)(httpd_req_t *));

  /** @brief WiFi manager. */
  WifiManager & wifi_;
  /** @brief Settings. */
  Config config_;
  /** @brief Value of the Authorization header of a valid update request. */
  std::string expected_authorization_;
  /** @brief HTTP server, or nullptr. */
  httpd_handle_t server_ = nullptr;
  /** @brief DNS server of the portal. */
  DnsServer dns_;
  /** @brief Function called before the firmware is written. */
  std::function<void()> before_update_;
  /** @brief Provider of the diagnostics text of `/info`, or empty. */
  std::function<std::string()> diagnostics_;
};

#endif  // WEB_SERVER_HPP
