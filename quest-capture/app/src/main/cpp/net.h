// Finds the computer on the local network and exchanges files with it over
// HTTP. Plain POSIX sockets, so tests/ can run this on a computer.
#pragma once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>

namespace rmscan {

struct Address {
    uint32_t ip = 0;  // network byte order
    uint16_t port = 0;
};

constexpr uint16_t kDiscoveryPort = 47810;
constexpr uint16_t kHttpPort = 47811;

// Asks the local network for the computer program. Waits up to a second.
std::optional<Address> discoverComputer(uint16_t discoveryPort = kDiscoveryPort);

struct Response {
    int status = 0;  // 0 if the computer could not be reached or the connection broke
    std::string body;
};

// One request per connection. Every call gives up after a few seconds without
// progress, and soon after stop becomes true.
class HttpClient {
public:
    HttpClient(Address address, std::string headers, const std::atomic<bool>& stop)
        : address_(address), headers_(std::move(headers)), stop_(stop) {}

    Response get(const std::string& path) { return request("GET", path, nullptr, nullptr); }
    Response post(const std::string& path) { return request("POST", path, nullptr, nullptr); }
    Response putFile(const std::string& path, const std::filesystem::path& file) { return request("PUT", path, &file, nullptr); }
    // Writes the body to a file, which is complete only if the status is 200.
    Response getFile(const std::string& path, const std::filesystem::path& file) { return request("GET", path, nullptr, &file); }

private:
    Response request(const char* method, const std::string& path, const std::filesystem::path* upload,
                     const std::filesystem::path* download);
    bool waitFor(int socket, short events) const;
    bool sendAll(int socket, const char* data, size_t size) const;

    Address address_;
    std::string headers_;  // each line ends with \r\n
    const std::atomic<bool>& stop_;
};

}  // namespace rmscan
