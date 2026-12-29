#include "transfer.h"

#include <arpa/inet.h>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <utility>

#include "model.h"

namespace fs = std::filesystem;

namespace rmscan {
namespace {

std::vector<std::string> namesIn(const fs::path& folder) {
    std::vector<std::string> names;
    std::error_code ec;
    for (fs::directory_iterator it(folder, ec), end; !ec && it != end; it.increment(ec)) names.push_back(it->path().filename().string());
    std::sort(names.begin(), names.end());  // names start with the time, so this is oldest first
    return names;
}

}  // namespace

std::string loadOrCreateKey(const fs::path& file) {
    std::string key;
    std::ifstream(file) >> key;
    if (key.size() == 32 && key.find_first_not_of("0123456789abcdef") == std::string::npos) return key;
    key.clear();
    std::random_device random;  // reads /dev/urandom
    for (int i = 0; i < 32; ++i) key += "0123456789abcdef"[random() % 16];
    std::ofstream(file) << key;
    return key;
}

Transfer::Transfer(fs::path root, std::string key, std::string code, uint16_t discoveryPort, uint16_t usbPort)
    : root_(std::move(root)), headers_("X-RMScan-Key: " + key + "\r\nX-RMScan-Code: " + code + "\r\n"), code_(std::move(code)),
      discoveryPort_(discoveryPort), usbPort_(usbPort) {
    std::error_code ec;
    fs::create_directories(root_ / "outbox", ec);
    fs::create_directories(root_ / "models", ec);
    thread_ = std::thread([this] { loop(); });
}

Transfer::~Transfer() {
    {
        std::lock_guard lock(mutex_);
        stop_ = true;
    }
    wake_.notify_one();
    thread_.join();
}

bool Transfer::send(const std::string& scan) {
    std::ofstream marker(root_ / "outbox" / scan);
    marker.close();
    if (!marker) return false;
    {
        std::lock_guard lock(mutex_);
        newWork_ = true;
        status_ = "LOOKING FOR COMPUTER";
    }
    wake_.notify_one();
    return true;
}

std::vector<std::string> Transfer::outbox() const { return namesIn(root_ / "outbox"); }

std::string Transfer::newestUnsent() const {
    const auto scans = namesIn(root_ / "captures");
    if (scans.empty()) return "";
    std::error_code ec;
    const std::string& newest = scans.back();
    const bool sent = fs::exists(root_ / "outbox" / newest, ec) || fs::exists(modelPath(newest), ec);
    return sent || !fs::exists(root_ / "captures" / newest / "frames.jsonl", ec) ? "" : newest;
}

int Transfer::photoCount(const std::string& scan) const {
    return int(namesIn(root_ / "captures" / scan / "images" / "right").size());
}

std::vector<std::string> Transfer::models() const {
    std::vector<std::string> scans;
    for (const std::string& name : namesIn(root_ / "models")) {
        if (fs::path(name).extension() == ".rmm") scans.push_back(fs::path(name).stem().string());
    }
    std::reverse(scans.begin(), scans.end());
    return scans;
}

std::string Transfer::status() const {
    std::lock_guard lock(mutex_);
    return status_;
}

std::optional<std::string> Transfer::takeArrived() {
    std::lock_guard lock(mutex_);
    return std::exchange(arrived_, std::nullopt);
}

void Transfer::setStatus(const std::string& text) {
    std::lock_guard lock(mutex_);
    status_ = text;
}

void Transfer::loop() {
    while (true) {
        {
            std::lock_guard lock(mutex_);
            newWork_ = false;
        }
        int waitSeconds = 0;  // 0: until there is new work
        const std::vector<std::string> scans = outbox();
        if (scans.empty()) {
            setStatus("");
        } else if (!connect()) {
            waitSeconds = 3;
        } else {
            HttpClient client(*computer_, headers_, stop_);
            bool waiting = false, failed = false;
            for (const std::string& scan : scans) {
                const Step step = advance(client, scan);
                waiting |= step == Step::Waiting;
                failed |= step == Step::Failed;
                if (step == Step::Offline) {
                    computer_.reset();
                    waiting = true;
                    break;
                }
            }
            // A failed scan stays in the outbox, because it can be built again on the computer.
            if (failed && !waiting) setStatus("SCAN FAILED, SEE COMPUTER");
            waitSeconds = waiting ? 3 : failed ? 30 : 1;
        }

        std::unique_lock lock(mutex_);
        const auto ready = [this] { return stop_ || newWork_; };
        if (waitSeconds > 0) wake_.wait_for(lock, std::chrono::seconds(waitSeconds), ready);
        else wake_.wait(lock, ready);
        if (stop_) return;
    }
}

// Leaves computer_ set to a computer that accepts this headset.
bool Transfer::connect() {
    // With a USB cable, adb forwards this port to the computer.
    const Address usb{htonl(INADDR_LOOPBACK), usbPort_};
    int status = 0;
    if (computer_) status = HttpClient(*computer_, headers_, stop_).get("/v1/hello").status;
    if (status == 0) {
        computer_ = usb;
        status = HttpClient(usb, headers_, stop_).get("/v1/hello").status;
    }
    if (status == 0 && (computer_ = discoverComputer(discoveryPort_))) {
        status = HttpClient(*computer_, headers_, stop_).get("/v1/hello").status;
    }
    if (status == 200) return true;
    if (status == 401) {
        setStatus("CODE " + code_ + ", ALLOW ON PC");
    } else {
        computer_.reset();
        setStatus("COMPUTER NOT FOUND");
    }
    return false;
}

Transfer::Step Transfer::advance(HttpClient& client, const std::string& scan) {
    const std::string base = "/v1/scans/" + scan;
    std::error_code ec;
    const Response reply = client.get(base);
    if (reply.status != 200) return Step::Offline;
    std::istringstream lines(reply.body);
    std::string state, text;
    std::getline(lines, state);
    std::getline(lines, text);

    if (state == "missing") {
        if (!fs::exists(root_ / "captures" / scan / "session.json", ec)) {
            fs::remove(root_ / "outbox" / scan, ec);  // deleted from the headset
            return Step::Finished;
        }
        return upload(client, scan) ? Step::Waiting : Step::Offline;
    }
    if (state == "failed") return Step::Failed;
    if (state != "done") {
        setStatus(text.empty() ? "COMPUTER IS BUSY" : text.substr(0, 28));
        return Step::Waiting;
    }

    setStatus("FETCHING MODEL");
    const fs::path partial = root_ / "models" / (scan + ".partial");
    if (client.getFile(base + "/model", partial).status != 200) return Step::Offline;
    if (!loadModel(partial)) {
        fs::remove(partial, ec);
        return Step::Failed;
    }
    fs::rename(partial, modelPath(scan), ec);
    if (ec) return Step::Failed;
    fs::remove(root_ / "outbox" / scan, ec);
    std::lock_guard lock(mutex_);
    arrived_ = scan;
    return Step::Finished;
}

bool Transfer::upload(HttpClient& client, const std::string& scan) {
    const std::string base = "/v1/scans/" + scan;
    const fs::path folder = root_ / "captures" / scan;
    const Response reply = client.get(base + "/files");
    if (reply.status != 200) return false;
    std::map<std::string, uint64_t> there;  // left from an upload that was cut off
    std::istringstream lines(reply.body);
    for (std::string name, size; lines >> size >> name;) there[name] = std::strtoull(size.c_str(), nullptr, 10);

    std::vector<std::string> files{"session.json", "frames.jsonl"};
    for (const char* side : {"images/left", "images/right"}) {
        for (const std::string& name : namesIn(folder / side)) files.push_back(std::string(side) + "/" + name);
    }
    for (size_t i = 0; i < files.size(); ++i) {
        setStatus("SENDING SCAN " + std::to_string(i * 100 / files.size()) + "%");
        std::error_code ec;
        const uint64_t size = fs::file_size(folder / files[i], ec);
        if (ec) return false;
        const auto known = there.find(files[i]);
        if (known != there.end() && known->second == size) continue;
        if (client.putFile(base + "/files/" + files[i], folder / files[i]).status != 200) return false;
    }
    return client.post(base + "/complete/" + std::to_string(files.size())).status == 200;
}

}  // namespace rmscan
