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
 * @file web_server.cpp
 * @brief HTTP server implementation (see web_server.hpp).
 */

#include "web_server.hpp"

#include <algorithm>
#include <cstring>
#include <memory>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mbedtls/base64.h"

namespace
{

/// Log tag of the web server.
constexpr char TAG[] = "web";

/// Largest body accepted by the portal in bytes.
constexpr size_t MAX_SAVE_BODY_BYTES = 512;

/// Size of the buffer used to receive the firmware in bytes.
constexpr size_t UPDATE_CHUNK_BYTES = 2048;

/// Stack size of the HTTP server task in bytes. The update needs room for its buffer.
constexpr size_t SERVER_STACK_SIZE = 8192;

/// Number of connections that can be open at the same time.
constexpr size_t SERVER_MAX_SOCKETS = 4;

/// Number of routes the server can hold.
constexpr size_t SERVER_MAX_ROUTES = 10;

/// Time the robot waits before restarting after an update, so the answer reaches the client.
constexpr uint32_t RESTART_DELAY_MS = 500;

/// Page of the portal. The network list is loaded by the page itself, so the page opens at once.
constexpr char PORTAL_PAGE[] = R"HTML(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Minibot WiFi</title>
<style>
body{font-family:sans-serif;margin:0;background:#f2f4f7;color:#1c2430}
main{max-width:26rem;margin:0 auto;padding:1.5rem}
h1{margin:0 0 .25rem}
label{display:block;margin:1rem 0 .25rem;font-weight:600}
input{box-sizing:border-box;width:100%;padding:.7rem;font-size:1rem;border:1px solid #b8c0cc;border-radius:.4rem}
button{margin-top:1.25rem;width:100%;padding:.8rem;font-size:1rem;border:0;border-radius:.4rem;background:#1769e0;color:#fff}
button:disabled{background:#8aa8d8}
label.check{display:flex;align-items:center;gap:.5rem;margin:.6rem 0 0;font-weight:400}
label.check input{width:auto}
#msg{margin-top:1rem;min-height:1.5rem}
.ok{color:#177a3c}.bad{color:#b3261e}
</style></head><body><main>
<h1>Minibot</h1>
<p>Choose the WiFi network the robot has to use.</p>
<form id="form">
<label for="ssid">Network</label>
<input id="ssid" list="networks" autocomplete="off" autocapitalize="none" required>
<datalist id="networks"></datalist>
<label for="password">Password</label>
<input id="password" type="password" autocomplete="off">
<label class="check"><input id="reveal" type="checkbox"> Show password</label>
<button id="send" type="submit">Connect</button>
</form>
<p id="msg"></p>
</main>
<script>
const $ = id => document.getElementById(id);
const show = (text, cls) => { $('msg').textContent = text; $('msg').className = cls || ''; };
const sleep = ms => new Promise(done => setTimeout(done, ms));

async function scan() {
  show('Looking for networks...');
  try {
    const networks = await (await fetch('/scan')).json();
    $('networks').replaceChildren(...networks.map(network => {
      const option = document.createElement('option');
      option.value = network.ssid;
      option.label = network.rssi + ' dBm' + (network.secure ? ', secured' : ', open');
      return option;
    }));
    show(networks.length + ' networks found. You can also type a hidden one.');
  } catch (error) {
    show('The scan failed. Type the name of the network.', 'bad');
  }
}

$('reveal').addEventListener('change', () => {
  $('password').type = $('reveal').checked ? 'text' : 'password';
});

$('form').addEventListener('submit', async event => {
  event.preventDefault();
  $('send').disabled = true;
  show('Connecting...');
  try {
    const answer = await fetch('/save', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ssid: $('ssid').value, password: $('password').value})
    });
    if (!answer.ok) throw new Error('Invalid data');
    for (let i = 0; i < 60; i++) {
      await sleep(1000);
      let state;
      try {
        state = await (await fetch('/status', {signal: AbortSignal.timeout(4000)})).json();
      } catch (error) {
        // The phone may be switching networks while the robot changes channel.
        continue;
      }
      if (state.submission === 'accepted') {
        show('Connected. The robot has the address ' + state.ip +
             '. Its own network will switch off: join your usual network again.', 'ok');
        return;
      }
      if (state.submission === 'rejected') {
        show('The robot could not connect. Check the name and the password.', 'bad');
        $('send').disabled = false;
        return;
      }
    }
    show('There is no answer yet. Check the robot.', 'bad');
  } catch (error) {
    show('Could not send the data: ' + error.message, 'bad');
  }
  $('send').disabled = false;
});

scan();
</script></body></html>
)HTML";

/**
 * @brief Name of a submission state, as the page expects it.
 *
 * @param submission The state.
 * @return The name.
 */
const char * submissionName(WifiManager::Submission submission)
{
  switch (submission)
  {
    case WifiManager::Submission::TRYING:
      return "trying";
    case WifiManager::Submission::ACCEPTED:
      return "accepted";
    case WifiManager::Submission::REJECTED:
      return "rejected";
    case WifiManager::Submission::NONE:
    default:
      return "none";
  }
}

/**
 * @brief Name of a station state.
 *
 * @param status The state.
 * @return The name.
 */
const char * statusName(WifiManager::Status status)
{
  switch (status)
  {
    case WifiManager::Status::CONNECTING:
      return "connecting";
    case WifiManager::Status::CONNECTED:
      return "connected";
    case WifiManager::Status::FAILED:
      return "failed";
    case WifiManager::Status::IDLE:
    default:
      return "idle";
  }
}

/** @brief Deleter of the cJSON objects. */
struct JsonDeleter
{
  /**
   * @brief Frees an object.
   *
   * @param json The object.
   */
  void operator()(cJSON * json) const
  {
    cJSON_Delete(json);
  }
};

/** @brief Owner of a cJSON object. */
using JsonPtr = std::unique_ptr<cJSON, JsonDeleter>;

/**
 * @brief Sends a plain text answer with a status.
 *
 * @param request The request.
 * @param status Status line, for example "400 Bad Request".
 * @param text The text.
 * @return ESP_OK if the answer was sent.
 */
esp_err_t sendText(httpd_req_t * request, const char * status, const char * text)
{
  httpd_resp_set_status(request, status);
  httpd_resp_set_type(request, "text/plain");
  return httpd_resp_send(request, text, HTTPD_RESP_USE_STRLEN);
}

}  // namespace

WebServer::WebServer(WifiManager & wifi, const Config & config)
    : wifi_(wifi), config_(config), dns_(config.portal_address)
{
  const std::string credentials = std::string(config.update_user) + ":" + config.update_password;
  unsigned char encoded[128] = {};
  size_t length = 0;
  mbedtls_base64_encode(encoded, sizeof(encoded), &length,
                        reinterpret_cast<const unsigned char *>(credentials.data()),
                        credentials.size());
  expected_authorization_ = "Basic " + std::string(reinterpret_cast<char *>(encoded), length);
}

WebServer::~WebServer()
{
  if (server_ != nullptr)
  {
    httpd_stop(server_);
  }
}

bool WebServer::start()
{
  httpd_config_t server_config = HTTPD_DEFAULT_CONFIG();
  server_config.stack_size = SERVER_STACK_SIZE;
  server_config.max_open_sockets = SERVER_MAX_SOCKETS;
  server_config.max_uri_handlers = SERVER_MAX_ROUTES;
  server_config.lru_purge_enable = true;
  server_config.uri_match_fn = httpd_uri_match_wildcard;
  // Error handlers have no route, so their request carries no user context of its own.
  server_config.global_user_ctx = this;
  if (httpd_start(&server_, &server_config) != ESP_OK)
  {
    ESP_LOGE(TAG, "Cannot start the HTTP server");
    server_ = nullptr;
    return false;
  }
  addRoute("/", HTTP_GET, &WebServer::handleIndex);
  addRoute("/scan", HTTP_GET, &WebServer::handleScan);
  addRoute("/save", HTTP_POST, &WebServer::handleSave);
  addRoute("/status", HTTP_GET, &WebServer::handleStatus);
  addRoute("/update", HTTP_POST, &WebServer::handleUpdate);
  addRoute("/info", HTTP_GET, &WebServer::handleInfo);
  httpd_register_err_handler(server_, HTTPD_404_NOT_FOUND, &WebServer::handleNotFound);
  ESP_LOGI(TAG, "HTTP server started");
  return true;
}

void WebServer::setPortalActive(bool active)
{
  if (active)
  {
    dns_.start();
  }
  else
  {
    dns_.stop();
  }
}

void WebServer::setDiagnostics(std::function<std::string()> provider)
{
  diagnostics_ = std::move(provider);
}

void WebServer::setBeforeUpdate(std::function<void()> callback)
{
  before_update_ = std::move(callback);
}

void WebServer::addRoute(const char * uri, httpd_method_t method,
                         esp_err_t (*handler)(httpd_req_t *))
{
  httpd_uri_t route = {};
  route.uri = uri;
  route.method = method;
  route.handler = handler;
  route.user_ctx = this;
  httpd_register_uri_handler(server_, &route);
}

bool WebServer::authorize(httpd_req_t * request) const
{
  char header[160] = {};
  if (httpd_req_get_hdr_value_str(request, "Authorization", header, sizeof(header)) == ESP_OK &&
      expected_authorization_ == header)
  {
    return true;
  }
  httpd_resp_set_status(request, "401 Unauthorized");
  httpd_resp_set_hdr(request, "WWW-Authenticate", "Basic realm=\"minibot\"");
  httpd_resp_send(request, "Unauthorized\n", HTTPD_RESP_USE_STRLEN);
  return false;
}

esp_err_t WebServer::sendJson(httpd_req_t * request, const std::string & json)
{
  httpd_resp_set_type(request, "application/json");
  return httpd_resp_send(request, json.c_str(), static_cast<ssize_t>(json.size()));
}

esp_err_t WebServer::handleIndex(httpd_req_t * request)
{
  const auto * self = static_cast<const WebServer *>(httpd_get_global_user_ctx(request->handle));
  if (!self->wifi_.portalActive())
  {
    return sendText(request, "200 OK", "Minibot\n");
  }
  httpd_resp_set_type(request, "text/html");
  return httpd_resp_send(request, PORTAL_PAGE, HTTPD_RESP_USE_STRLEN);
}

esp_err_t WebServer::handleScan(httpd_req_t * request)
{
  auto * self = static_cast<WebServer *>(request->user_ctx);
  if (!self->wifi_.portalActive())
  {
    return httpd_resp_send_err(request, HTTPD_404_NOT_FOUND, nullptr);
  }
  JsonPtr list(cJSON_CreateArray());
  for (const auto & network : self->wifi_.scan())
  {
    cJSON * entry = cJSON_CreateObject();
    cJSON_AddStringToObject(entry, "ssid", network.ssid.c_str());
    cJSON_AddNumberToObject(entry, "rssi", network.rssi);
    cJSON_AddBoolToObject(entry, "secure", network.secure);
    cJSON_AddItemToArray(list.get(), entry);
  }
  std::unique_ptr<char, decltype(&cJSON_free)> text(cJSON_PrintUnformatted(list.get()),
                                                    &cJSON_free);
  return sendJson(request, text ? text.get() : "[]");
}

esp_err_t WebServer::handleSave(httpd_req_t * request)
{
  auto * self = static_cast<WebServer *>(request->user_ctx);
  if (!self->wifi_.portalActive())
  {
    return httpd_resp_send_err(request, HTTPD_404_NOT_FOUND, nullptr);
  }
  if (request->content_len == 0 || request->content_len > MAX_SAVE_BODY_BYTES)
  {
    return sendText(request, "400 Bad Request", "Invalid size\n");
  }
  char body[MAX_SAVE_BODY_BYTES + 1] = {};
  size_t received = 0;
  while (received < request->content_len)
  {
    const int count = httpd_req_recv(request, body + received, request->content_len - received);
    if (count == HTTPD_SOCK_ERR_TIMEOUT)
    {
      continue;
    }
    if (count <= 0)
    {
      return ESP_FAIL;
    }
    received += static_cast<size_t>(count);
  }
  const JsonPtr json(cJSON_Parse(body));
  const cJSON * ssid = json ? cJSON_GetObjectItem(json.get(), "ssid") : nullptr;
  const cJSON * password = json ? cJSON_GetObjectItem(json.get(), "password") : nullptr;
  if (!cJSON_IsString(ssid) ||
      !self->wifi_.setCredentials(ssid->valuestring,
                                  cJSON_IsString(password) ? password->valuestring : ""))
  {
    return sendText(request, "400 Bad Request", "Invalid network\n");
  }
  return sendJson(request, "{\"ok\":true}");
}

esp_err_t WebServer::handleStatus(httpd_req_t * request)
{
  const auto * self = static_cast<const WebServer *>(request->user_ctx);
  if (!self->wifi_.portalActive())
  {
    return httpd_resp_send_err(request, HTTPD_404_NOT_FOUND, nullptr);
  }
  JsonPtr json(cJSON_CreateObject());
  cJSON_AddStringToObject(json.get(), "submission", submissionName(self->wifi_.submission()));
  cJSON_AddStringToObject(json.get(), "station", statusName(self->wifi_.status()));
  cJSON_AddStringToObject(json.get(), "ip", self->wifi_.ipAddress().c_str());
  std::unique_ptr<char, decltype(&cJSON_free)> text(cJSON_PrintUnformatted(json.get()),
                                                    &cJSON_free);
  return sendJson(request, text ? text.get() : "{}");
}

esp_err_t WebServer::handleInfo(httpd_req_t * request)
{
  const auto * self = static_cast<const WebServer *>(request->user_ctx);
  const esp_app_desc_t * application = esp_app_get_description();
  const esp_partition_t * running = esp_ota_get_running_partition();
  JsonPtr json(cJSON_CreateObject());
  cJSON_AddStringToObject(json.get(), "version", application->version);
  cJSON_AddStringToObject(json.get(), "built", application->date);
  cJSON_AddStringToObject(json.get(), "partition", running != nullptr ? running->label : "");
  cJSON_AddStringToObject(json.get(), "station", statusName(self->wifi_.status()));
  if (self->diagnostics_)
  {
    cJSON_AddStringToObject(json.get(), "diagnostics", self->diagnostics_().c_str());
  }
  std::unique_ptr<char, decltype(&cJSON_free)> text(cJSON_PrintUnformatted(json.get()),
                                                    &cJSON_free);
  return sendJson(request, text ? text.get() : "{}");
}

esp_err_t WebServer::handleUpdate(httpd_req_t * request)
{
  auto * self = static_cast<WebServer *>(request->user_ctx);
  if (!self->authorize(request))
  {
    return ESP_OK;
  }
  const esp_partition_t * target = esp_ota_get_next_update_partition(nullptr);
  if (target == nullptr || request->content_len == 0 || request->content_len > target->size)
  {
    return sendText(request, "400 Bad Request", "No room for this image\n");
  }
  ESP_LOGI(TAG, "Updating '%s' with %u bytes", target->label,
           static_cast<unsigned>(request->content_len));
  if (self->before_update_)
  {
    self->before_update_();
  }

  esp_ota_handle_t handle = 0;
  if (esp_ota_begin(target, request->content_len, &handle) != ESP_OK)
  {
    return sendText(request, "500 Internal Server Error", "Cannot start the update\n");
  }
  const std::unique_ptr<char[]> chunk(new char[UPDATE_CHUNK_BYTES]);
  size_t remaining = request->content_len;
  while (remaining > 0)
  {
    const int count = httpd_req_recv(request, chunk.get(), std::min(remaining, UPDATE_CHUNK_BYTES));
    if (count == HTTPD_SOCK_ERR_TIMEOUT)
    {
      continue;
    }
    if (count <= 0 || esp_ota_write(handle, chunk.get(), static_cast<size_t>(count)) != ESP_OK)
    {
      esp_ota_abort(handle);
      ESP_LOGE(TAG, "The update was interrupted");
      return sendText(request, "500 Internal Server Error", "Update failed\n");
    }
    remaining -= static_cast<size_t>(count);
  }
  // The end checks the image: its header, its size and its checksum.
  if (esp_ota_end(handle) != ESP_OK || esp_ota_set_boot_partition(target) != ESP_OK)
  {
    ESP_LOGE(TAG, "The image is not valid");
    return sendText(request, "400 Bad Request", "Invalid image\n");
  }
  sendText(request, "200 OK", "Updated: restarting\n");
  ESP_LOGI(TAG, "Update done: restarting");
  vTaskDelay(pdMS_TO_TICKS(RESTART_DELAY_MS));
  esp_restart();
  return ESP_OK;
}

esp_err_t WebServer::handleNotFound(httpd_req_t * request, httpd_err_code_t error)
{
  (void)error;
  const auto * self = static_cast<const WebServer *>(request->user_ctx);
  if (self == nullptr || !self->wifi_.portalActive())
  {
    return sendText(request, "404 Not Found", "Not found\n");
  }
  // Phones test a known address and open the portal if they are redirected.
  const std::string location = std::string("http://") + self->config_.portal_address + "/";
  httpd_resp_set_status(request, "302 Found");
  httpd_resp_set_hdr(request, "Location", location.c_str());
  return httpd_resp_send(request, "Redirecting to the portal\n", HTTPD_RESP_USE_STRLEN);
}
