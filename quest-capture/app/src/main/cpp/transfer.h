// Sends finished scans to the computer in the background and fetches the
// models it builds. No Android types here, so tests/ can run this on a computer.
#pragma once

#include <atomic>
#include <condition_variable>
#include <filesystem>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "net.h"

namespace rmscan {

// Folders below root: captures/ID (photos), outbox/ID (an empty file for each
// scan that still needs its model) and models/ID.rmm. The outbox makes a
// transfer continue after the app or the computer program restarts.
class Transfer {
public:
    // key identifies this headset to the computer: 32 lowercase hex digits.
    // code is four digits that the person compares when first connecting.
    Transfer(std::filesystem::path root, std::string key, std::string code, uint16_t discoveryPort = kDiscoveryPort,
             uint16_t usbPort = kHttpPort);
    ~Transfer();

    bool send(const std::string& scan);
    // The newest scan that was not sent yet, or an empty string.
    std::string newestUnsent() const;
    int photoCount(const std::string& scan) const;  // left and right together count as one
    // Finished models, newest first.
    std::vector<std::string> models() const;
    std::filesystem::path modelPath(const std::string& scan) const { return root_ / "models" / (scan + ".rmm"); }

    // A line of up to 28 characters for the headset, empty if there is nothing to tell.
    std::string status() const;
    // The model that arrived since the last call, if any.
    std::optional<std::string> takeArrived();

private:
    enum class Step { Finished, Waiting, Failed, Offline };

    void loop();
    std::vector<std::string> outbox() const;
    bool connect();
    Step advance(HttpClient& client, const std::string& scan);
    bool upload(HttpClient& client, const std::string& scan);
    void setStatus(const std::string& text);

    const std::filesystem::path root_;
    const std::string headers_, code_;
    const uint16_t discoveryPort_, usbPort_;
    std::optional<Address> computer_;  // transfer thread only
    std::atomic<bool> stop_{false};

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    // Guarded by mutex_:
    bool newWork_ = true;
    std::string status_;
    std::optional<std::string> arrived_;

    std::thread thread_;
};

// The key from this file, which is created with a random key if it is missing.
std::string loadOrCreateKey(const std::filesystem::path& file);

}  // namespace rmscan
