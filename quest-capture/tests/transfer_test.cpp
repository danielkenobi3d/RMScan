// The headset's side of a transfer, for computer/tests/test_transfer.py.
// Usage: transfer_test ROOT CODE DISCOVERY_PORT USB_PORT [SCAN]
// Sends SCAN if given, prints each new status, and exits when the outbox is empty.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <thread>

#include "../app/src/main/cpp/transfer.h"

int main(int argc, char** argv) {
    if (argc < 5) return 2;
    const std::filesystem::path root = argv[1];
    rmscan::Transfer transfer(root, rmscan::loadOrCreateKey(root / "headset-key"), argv[2], uint16_t(std::atoi(argv[3])),
                              uint16_t(std::atoi(argv[4])));
    if (argc > 5 && !transfer.send(argv[5])) return 1;
    std::string shown;
    while (true) {
        const std::string status = transfer.status();
        if (status != shown) std::printf("%s\n", (shown = status).c_str());
        std::fflush(stdout);
        if (const auto scan = transfer.takeArrived()) std::printf("ARRIVED %s\n", scan->c_str());
        if (std::filesystem::is_empty(root / "outbox") && status.empty()) return 0;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}
