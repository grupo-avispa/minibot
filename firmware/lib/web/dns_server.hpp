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
 * @file dns_server.hpp
 * @brief DNS server that answers every name with the address of the robot.
 */

#ifndef DNS_SERVER_HPP
#define DNS_SERVER_HPP

#include <atomic>
#include <cstddef>
#include <cstdint>

/**
 * @brief Answers every DNS query with one fixed IPv4 address.
 *
 * It is what makes a phone that joined the access point open the portal: whatever name the phone
 * asks for, it ends in the web server of the robot.
 */
class DnsServer
{
public:
  /**
   * @brief Stores the address to answer with.
   *
   * @param address IPv4 address as dotted-decimal text.
   */
  explicit DnsServer(const char * address);

  /**
   * @brief Stops the server.
   */
  ~DnsServer();

  DnsServer(const DnsServer &) = delete;
  DnsServer & operator=(const DnsServer &) = delete;
  DnsServer(DnsServer &&) = delete;
  DnsServer & operator=(DnsServer &&) = delete;

  /**
   * @brief Opens the UDP port 53 and starts answering. It does nothing if it is running.
   *
   * @return True if the server is running.
   */
  bool start();

  /**
   * @brief Stops answering and closes the port. It does nothing if it is stopped.
   */
  void stop();

  /**
   * @brief Builds the answer to a query.
   *
   * @param query The query as received.
   * @param query_length Length of the query in bytes.
   * @param address IPv4 address in network byte order.
   * @param reply Receives the answer. It must have room for query_length plus 16 bytes.
   * @return Length of the answer in bytes, or 0 if the query cannot be answered.
   */
  static size_t buildReply(const uint8_t * query, size_t query_length, uint32_t address,
                           uint8_t * reply);

private:
  /**
   * @brief Entry point of the server task.
   *
   * @param arg The DnsServer.
   */
  static void taskEntry(void * arg);

  /**
   * @brief Receives the queries and answers them until stop() is called.
   */
  void run();

  /** @brief IPv4 address of the answers in network byte order. */
  uint32_t address_;
  /** @brief UDP socket, or -1. */
  int socket_ = -1;
  /** @brief False asks the task to finish. */
  std::atomic<bool> running_{false};
  /** @brief True once the task has finished. */
  std::atomic<bool> finished_{true};
};

#endif  // DNS_SERVER_HPP
