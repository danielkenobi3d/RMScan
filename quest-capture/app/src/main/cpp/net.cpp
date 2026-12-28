#include "net.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <vector>

namespace rmscan {
namespace {

constexpr int kStallMs = 10'000;
constexpr int kPollMs = 200;
constexpr size_t kMaxTextBody = 1 << 20;
constexpr size_t kMaxHeader = 16 * 1024;
constexpr uint64_t kMaxDownload = 512ull << 20;

struct Socket {
    int fd;
    explicit Socket(int type) : fd(socket(AF_INET, type | SOCK_CLOEXEC, 0)) {}
    ~Socket() { if (fd >= 0) close(fd); }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;
};

sockaddr_in toSockaddr(const Address& address) {
    sockaddr_in out{};
    out.sin_family = AF_INET;
    out.sin_addr.s_addr = address.ip;
    out.sin_port = htons(address.port);
    return out;
}

}  // namespace

std::optional<Address> discoverComputer(uint16_t discoveryPort) {
    const Socket sock(SOCK_DGRAM);
    const int yes = 1;
    if (sock.fd < 0 || setsockopt(sock.fd, SOL_SOCKET, SO_BROADCAST, &yes, sizeof yes) != 0) return std::nullopt;
    const sockaddr_in everyone = toSockaddr({htonl(INADDR_BROADCAST), discoveryPort});
    // Wi-Fi drops broadcasts now and then, so ask more than once.
    for (int attempt = 0; attempt < 3; ++attempt) {
        sendto(sock.fd, "RMSCAN1?", 8, 0, reinterpret_cast<const sockaddr*>(&everyone), sizeof everyone);
        pollfd ready{sock.fd, POLLIN, 0};
        if (poll(&ready, 1, 330) <= 0) continue;
        char reply[65] = {};
        sockaddr_in sender{};
        socklen_t length = sizeof sender;
        const ssize_t size = recvfrom(sock.fd, reply, sizeof reply - 1, 0, reinterpret_cast<sockaddr*>(&sender), &length);
        if (size <= 8 || std::strncmp(reply, "RMSCAN1 ", 8) != 0) continue;
        const int port = std::atoi(reply + 8);
        if (port > 0 && port < 65536) return Address{sender.sin_addr.s_addr, uint16_t(port)};
    }
    return std::nullopt;
}

bool HttpClient::waitFor(int socket, short events) const {
    for (int waited = 0; waited < kStallMs && !stop_; waited += kPollMs) {
        pollfd ready{socket, events, 0};
        const int result = poll(&ready, 1, kPollMs);
        if (result > 0) return true;
        if (result < 0 && errno != EINTR) return false;
    }
    return false;
}

bool HttpClient::sendAll(int socket, const char* data, size_t size) const {
    while (size > 0) {
        if (!waitFor(socket, POLLOUT)) return false;
        const ssize_t sent = send(socket, data, size, MSG_NOSIGNAL);
        if (sent < 0 && (errno == EAGAIN || errno == EINTR)) continue;
        if (sent <= 0) return false;
        data += sent;
        size -= size_t(sent);
    }
    return true;
}

Response HttpClient::request(const char* method, const std::string& path, const std::filesystem::path* upload,
                             const std::filesystem::path* download) {
    uint64_t uploadSize = 0;
    std::ifstream in;
    if (upload) {
        in.open(*upload, std::ios::binary | std::ios::ate);
        if (!in) return {};
        uploadSize = uint64_t(in.tellg());
        in.seekg(0);
    }

    const Socket sock(SOCK_STREAM);
    if (sock.fd < 0) return {};
    fcntl(sock.fd, F_SETFL, O_NONBLOCK);
    const sockaddr_in target = toSockaddr(address_);
    if (connect(sock.fd, reinterpret_cast<const sockaddr*>(&target), sizeof target) != 0) {
        int error = 0;
        socklen_t length = sizeof error;
        if (errno != EINPROGRESS || !waitFor(sock.fd, POLLOUT) ||
            getsockopt(sock.fd, SOL_SOCKET, SO_ERROR, &error, &length) != 0 || error != 0) return {};
    }

    const std::string head = std::string(method) + " " + path + " HTTP/1.1\r\nHost: rmscan\r\nConnection: close\r\n" + headers_ +
                             "Content-Length: " + std::to_string(uploadSize) + "\r\n\r\n";
    if (!sendAll(sock.fd, head.data(), head.size())) return {};
    std::vector<char> buffer(256 * 1024);
    while (uploadSize > 0) {
        in.read(buffer.data(), std::streamsize(std::min<uint64_t>(buffer.size(), uploadSize)));
        const size_t got = size_t(in.gcount());
        if (got == 0 || !sendAll(sock.fd, buffer.data(), got)) return {};
        uploadSize -= got;
    }

    const auto receive = [&]() -> ssize_t {
        while (true) {
            if (!waitFor(sock.fd, POLLIN)) return -1;
            const ssize_t size = recv(sock.fd, buffer.data(), buffer.size(), 0);
            if (size >= 0 || (errno != EAGAIN && errno != EINTR)) return size;
        }
    };

    std::string received;
    size_t headEnd;
    while ((headEnd = received.find("\r\n\r\n")) == std::string::npos) {
        const ssize_t size = receive();
        if (size <= 0 || received.size() > kMaxHeader) return {};
        received.append(buffer.data(), size_t(size));
    }
    Response response;
    if (received.compare(0, 9, "HTTP/1.1 ") != 0 && received.compare(0, 9, "HTTP/1.0 ") != 0) return {};
    const int status = std::atoi(received.c_str() + 9);
    // The computer program always sends this header, spelled like this.
    const size_t field = received.find("\r\nContent-Length: ");
    if (field == std::string::npos || field > headEnd) return {};
    uint64_t left = std::strtoull(received.c_str() + field + 18, nullptr, 10);
    received.erase(0, headEnd + 4);

    std::ofstream out;
    const bool toFile = download && status == 200;
    if (left > (toFile ? kMaxDownload : kMaxTextBody)) return {};
    if (toFile) out.open(*download, std::ios::binary);
    const auto take = [&](const char* data, size_t size) {
        size = size_t(std::min<uint64_t>(size, left));
        if (toFile) out.write(data, std::streamsize(size));
        else response.body.append(data, size);
        left -= size;
    };
    take(received.data(), received.size());
    while (left > 0) {
        const ssize_t size = receive();
        if (size <= 0) return {};
        take(buffer.data(), size_t(size));
    }
    if (toFile) {
        out.close();
        if (!out) return {};
    }
    response.status = status;
    return response;
}

}  // namespace rmscan
