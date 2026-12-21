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
 * @file dns_server.cpp
 * @brief DNS server implementation (see dns_server.hpp).
 */

#include "dns_server.hpp"

#include <cstring>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

namespace
{

/// Log tag of the DNS server.
constexpr char TAG[] = "dns";

/// UDP port of the DNS.
constexpr uint16_t DNS_PORT = 53;

/// Largest query that is answered, in bytes.
constexpr size_t MAX_QUERY_BYTES = 256;

/// Size of the DNS header in bytes.
constexpr size_t HEADER_BYTES = 12;

/// Size of the answer record appended to the query in bytes.
constexpr size_t ANSWER_BYTES = 16;

/// Query type of an IPv4 address.
constexpr uint16_t TYPE_A = 1;

/// Time to live of the answers in seconds. It is short so the phone forgets the portal quickly.
constexpr uint8_t ANSWER_TTL_SECONDS = 30;

/// Time the receive waits before checking if the server must stop, in seconds.
constexpr int RECEIVE_TIMEOUT_SECONDS = 1;

/// Time stop() waits for the task in milliseconds.
constexpr int STOP_TIMEOUT_MS = 3000;

/// Stack size of the task in bytes.
constexpr uint32_t TASK_STACK_SIZE = 3072;

/// Priority of the task.
constexpr UBaseType_t TASK_PRIORITY = 3;

}  // namespace

DnsServer::DnsServer(const char * address) : address_(inet_addr(address))
{
}

DnsServer::~DnsServer()
{
  stop();
}

bool DnsServer::start()
{
  if (running_)
  {
    return true;
  }
  socket_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (socket_ < 0)
  {
    ESP_LOGE(TAG, "Cannot create the socket");
    return false;
  }
  sockaddr_in local = {};
  local.sin_family = AF_INET;
  local.sin_port = htons(DNS_PORT);
  local.sin_addr.s_addr = htonl(INADDR_ANY);
  timeval timeout = {};
  timeout.tv_sec = RECEIVE_TIMEOUT_SECONDS;
  if (bind(socket_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) != 0 ||
      setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) != 0)
  {
    ESP_LOGE(TAG, "Cannot bind the port %d", DNS_PORT);
    close(socket_);
    socket_ = -1;
    return false;
  }
  running_ = true;
  finished_ = false;
  if (xTaskCreate(&DnsServer::taskEntry, "dns", TASK_STACK_SIZE, this, TASK_PRIORITY, nullptr) !=
      pdPASS)
  {
    running_ = false;
    finished_ = true;
    close(socket_);
    socket_ = -1;
    return false;
  }
  return true;
}

void DnsServer::stop()
{
  running_ = false;
  for (int waited = 0; !finished_ && waited < STOP_TIMEOUT_MS; waited += 50)
  {
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

size_t DnsServer::buildReply(const uint8_t * query, size_t query_length, uint32_t address,
                             uint8_t * reply)
{
  // Only a standard query with one question is answered.
  if (query_length <= HEADER_BYTES || (query[2] & 0x80) != 0 || query[4] != 0 || query[5] != 1)
  {
    return 0;
  }
  size_t index = HEADER_BYTES;
  while (index < query_length && query[index] != 0)
  {
    index += static_cast<size_t>(query[index]) + 1;
  }
  const size_t question_end = index + 1 + 4;
  if (question_end > query_length)
  {
    return 0;
  }
  const uint16_t type = static_cast<uint16_t>((query[question_end - 4] << 8) | query[question_end - 3]);

  std::memcpy(reply, query, question_end);
  // Response, recursion desired as in the query and recursion available.
  reply[2] = static_cast<uint8_t>(0x80 | (query[2] & 0x01));
  reply[3] = 0x80;
  const bool answer = type == TYPE_A;
  reply[6] = 0;
  reply[7] = answer ? 1 : 0;
  std::memset(&reply[8], 0, 4);
  if (!answer)
  {
    return question_end;
  }
  const uint8_t record[ANSWER_BYTES - 4] = {0xC0, 0x0C, 0x00, TYPE_A, 0x00, 0x01,
                                            0x00, 0x00, 0x00, ANSWER_TTL_SECONDS, 0x00, 0x04};
  std::memcpy(&reply[question_end], record, sizeof(record));
  std::memcpy(&reply[question_end + sizeof(record)], &address, 4);
  return question_end + ANSWER_BYTES;
}

void DnsServer::taskEntry(void * arg)
{
  static_cast<DnsServer *>(arg)->run();
  vTaskDelete(nullptr);
}

void DnsServer::run()
{
  uint8_t query[MAX_QUERY_BYTES];
  uint8_t reply[MAX_QUERY_BYTES + ANSWER_BYTES];
  while (running_)
  {
    sockaddr_in client = {};
    socklen_t client_length = sizeof(client);
    const int received = recvfrom(socket_, query, sizeof(query), 0,
                                  reinterpret_cast<sockaddr *>(&client), &client_length);
    if (received <= 0)
    {
      continue;
    }
    const size_t length = buildReply(query, static_cast<size_t>(received), address_, reply);
    if (length > 0)
    {
      sendto(socket_, reply, length, 0, reinterpret_cast<sockaddr *>(&client), client_length);
    }
  }
  close(socket_);
  socket_ = -1;
  finished_ = true;
}
