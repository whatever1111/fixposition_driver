/**
 * \verbatim
 * ___    ___
 * \  \  /  /
 *  \  \/  /   Copyright (c) Fixposition AG (www.fixposition.com) and contributors
 *  /  /\  \   License: see the LICENSE file
 * /__/  \__\
 * \endverbatim
 *
 * @file
 * @brief Reconnect after the sensor closes a working TCP connection
 */

/* LIBC/STL */
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

/* EXTERNAL */
#include <arpa/inet.h>
#include <dirent.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

/* PACKAGE */
#include "fixposition_driver_lib/fixposition_driver.hpp"

namespace {

const std::string CORRIMU_FRAME =
    "$FP,CORRIMU,2,2438,501103.343301,0.148529,-0.042478,9.816407,0.000228,0.000063,0.000091,1,1,*55\r\n";

// Hang protection only; receiving data or a connection wakes the waits immediately.
constexpr int WAIT_TIMEOUT_MS = 10000;

// Observe real transport boundaries. Only pause the first write, after the sender took its generation.
class GatedDriver : public fixposition::FixpositionDriver {
   public:
    using FixpositionDriver::FixpositionDriver;
    std::promise<void> queued;
    std::promise<void> resume;
    std::promise<void> timeout_after_data;
    std::promise<void> reconnected;
    int probe[2] = {-1, -1};
    std::atomic<bool> reuse_fd{false};

    bool Write(const uint8_t* buf, std::size_t size, uint64_t generation) override {
        if (buf[0] == 'A') {
            queued.set_value();
            if (resume.get_future().wait_for(std::chrono::seconds(10)) != std::future_status::ready) {
                return false;
            }
        }
        return FixpositionDriver::Write(buf, size, generation);
    }

    void Disconnect() override {
        FixpositionDriver::Disconnect();
        if (reuse_fd && probe[0] < 0) {
            EXPECT_EQ(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, probe), 0);
        }
    }

    std::size_t Read(uint8_t* buf, std::size_t size, int timeout) override {
        const auto count = FixpositionDriver::Read(buf, size, timeout);
        if (count > 0) {
            saw_data_ = true;
        } else if (saw_data_ && IsConnected() && !saw_timeout_) {
            saw_timeout_ = true;
            timeout_after_data.set_value();
        }
        return count;
    }

   private:
    bool saw_data_ = false;
    bool saw_timeout_ = false;
};

class TcpReconnectTest : public ::testing::Test {
   protected:
    void SetUp() override {
        listen_fd_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        ASSERT_GE(listen_fd_, 0) << std::strerror(errno);
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        ASSERT_EQ(bind(listen_fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0) << std::strerror(errno);
        ASSERT_EQ(listen(listen_fd_, 1), 0) << std::strerror(errno);
        socklen_t address_size = sizeof(address);
        ASSERT_EQ(getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&address), &address_size), 0)
            << std::strerror(errno);

        fixposition::DriverParams params;
        params.stream_ = "tcpcli://127.0.0.1:" + std::to_string(ntohs(address.sin_port));
        params.reconnect_delay_ = 0.01;
        driver_ = std::make_unique<GatedDriver>(params);
        driver_->SetConnectionObserver([this] {
            if (++connections_ == 2) {
                driver_->reconnected.set_value();
            }
        });
        driver_->AddFpaObserver("FP_A-CORRIMU", [this](const auto& payload) {
            const auto& imu = dynamic_cast<const fpsdk::common::parser::fpa::FpaCorrimuPayload&>(payload);
            std::lock_guard<std::mutex> lock(mutex_);
            imu_x_.push_back(imu.acc.values[0]);
        });
        driver_->AddRawObserver([this](const fpsdk::common::parser::ParserMsg& msg) {
            EXPECT_EQ(msg.seq_, ++sequence_);
            if (std::string(msg.data_.begin(), msg.data_.end()) == CORRIMU_FRAME) {
                std::lock_guard<std::mutex> lock(mutex_);
                ++frames_received_;
                received_.notify_one();
            }
        });
        // Reserve and release the lowest fd immediately before the driver's socket().
        expected_fd_ = socket(AF_INET, SOCK_STREAM, 0);
        ASSERT_GE(expected_fd_, 0);
        close(expected_fd_);
        ASSERT_TRUE(driver_->StartDriver());
    }

    void TearDown() override {
        // Join the worker before destroying any state captured by its observer.
        if (driver_) {
            driver_->StopDriver();
            for (const int fd : driver_->probe) {
                if (fd >= 0) {
                    close(fd);
                }
            }
            driver_.reset();
        }
        if (sensor_fd_ >= 0) {
            close(sensor_fd_);
        }
        if (listen_fd_ >= 0) {
            close(listen_fd_);
        }
    }

    void AcceptSensorConnection() {
        pollfd pending{listen_fd_, POLLIN, 0};
        ASSERT_EQ(poll(&pending, 1, WAIT_TIMEOUT_MS), 1) << "Timed out waiting for a TCP connection";
        ASSERT_NE(pending.revents & POLLIN, 0);
        sensor_fd_ = accept4(listen_fd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
        ASSERT_GE(sensor_fd_, 0) << std::strerror(errno);
    }

    void SendFrame(const std::string& data = CORRIMU_FRAME) {
        ASSERT_EQ(send(sensor_fd_, data.data(), data.size(), MSG_DONTWAIT | MSG_NOSIGNAL),
                  static_cast<ssize_t>(data.size()))
            << std::strerror(errno);
    }

    bool WaitForFrames(const std::size_t count) {
        std::unique_lock<std::mutex> lock(mutex_);
        return received_.wait_for(lock, std::chrono::milliseconds(WAIT_TIMEOUT_MS),
                                  [this, count] { return frames_received_ >= count; });
    }

    int listen_fd_ = -1;
    int sensor_fd_ = -1;
    std::mutex mutex_;
    std::condition_variable received_;
    std::size_t frames_received_ = 0;  // Guarded by mutex_.
    std::unique_ptr<GatedDriver> driver_;
    std::vector<double> imu_x_;
    int expected_fd_ = -1;
    int connections_ = 0;
    uint64_t sequence_ = 0;
};

TEST_F(TcpReconnectTest, QueuedWriteCannotCrossFinOrReusedDescriptor) {
    ASSERT_NO_FATAL_FAILURE(AcceptSensorConnection());
    driver_->reuse_fd = true;
    auto sender = std::async(std::launch::async, [this] {
        const uint8_t old = 'A';
        driver_->SendCorrectionData(&old, 1);
    });
    ASSERT_EQ(driver_->queued.get_future().wait_for(std::chrono::seconds(5)), std::future_status::ready);
    ASSERT_EQ(shutdown(sensor_fd_, SHUT_WR), 0);
    ASSERT_EQ(driver_->reconnected.get_future().wait_for(std::chrono::seconds(5)), std::future_status::ready);
    close(sensor_fd_);
    ASSERT_NO_FATAL_FAILURE(AcceptSensorConnection());
    ASSERT_EQ(driver_->probe[0], expected_fd_);
    driver_->resume.set_value();
    sender.get();
    const uint8_t fresh = 'B';
    driver_->SendCorrectionData(&fresh, 1);
    pollfd pending{sensor_fd_, POLLIN, 0};
    ASSERT_EQ(poll(&pending, 1, WAIT_TIMEOUT_MS), 1);
    uint8_t data[2]{};
    ASSERT_EQ(recv(sensor_fd_, data, sizeof(data), MSG_DONTWAIT), 1);
    EXPECT_EQ(data[0], fresh);
    EXPECT_EQ(recv(driver_->probe[1], data, sizeof(data), MSG_DONTWAIT), -1);
    EXPECT_EQ(errno, EAGAIN);
}

TEST_F(TcpReconnectTest, SimultaneousFailedSendsAreSafe) {
    driver_->StopDriver();
    std::promise<void> start;
    const auto ready = start.get_future().share();
    auto send = [this, ready] {
        ready.wait();
        const uint8_t byte = 'B';
        for (int i = 0; i < 32; ++i) {
            driver_->SendCorrectionData(&byte, 1);
        }
    };
    auto sender = std::async(std::launch::async, send);
    start.set_value();
    send();
    sender.get();
}

const std::string PREFIX = "$FP,CORRIMU,2,2438,501103.343301,";
const std::string SUFFIX = "0.948521,-0.042478,9.816407,0.000228,0.000063,0.000091,1,1,*55\r\n";

TEST_F(TcpReconnectTest, DropsPartialFrameAcrossConnections) {
    ASSERT_NO_FATAL_FAILURE(AcceptSensorConnection());
    ASSERT_NO_FATAL_FAILURE(SendFrame(PREFIX));
    ASSERT_EQ(shutdown(sensor_fd_, SHUT_WR), 0);
    close(sensor_fd_);
    sensor_fd_ = -1;
    ASSERT_NO_FATAL_FAILURE(AcceptSensorConnection());
    ASSERT_NO_FATAL_FAILURE(SendFrame(SUFFIX + CORRIMU_FRAME));
    ASSERT_TRUE(WaitForFrames(1));
    std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_EQ(imu_x_, (std::vector<double>{0.148529}));
}

TEST_F(TcpReconnectTest, KeepsPartialFrameAcrossReadTimeout) {
    ASSERT_NO_FATAL_FAILURE(AcceptSensorConnection());
    ASSERT_NO_FATAL_FAILURE(SendFrame(PREFIX));
    ASSERT_EQ(driver_->timeout_after_data.get_future().wait_for(std::chrono::seconds(5)), std::future_status::ready);
    ASSERT_NO_FATAL_FAILURE(SendFrame(SUFFIX + CORRIMU_FRAME));
    ASSERT_TRUE(WaitForFrames(1));
    std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_EQ(imu_x_, (std::vector<double>{0.948521, 0.148529}));
}

TEST_F(TcpReconnectTest, ReconnectsAfterOrderlyPeerClose) {
    ASSERT_NO_FATAL_FAILURE(AcceptSensorConnection());
    ASSERT_NO_FATAL_FAILURE(SendFrame());
    ASSERT_TRUE(WaitForFrames(1)) << "The first connection did not deliver the frame";

    // Send FIN, not RST: the regression is recv() returning zero on an orderly close.
    ASSERT_EQ(shutdown(sensor_fd_, SHUT_WR), 0) << std::strerror(errno);
    ASSERT_EQ(close(sensor_fd_), 0) << std::strerror(errno);
    sensor_fd_ = -1;

    ASSERT_NO_FATAL_FAILURE(AcceptSensorConnection()) << "No second TCP connection after orderly peer close";
    ASSERT_NO_FATAL_FAILURE(SendFrame());
    ASSERT_TRUE(WaitForFrames(2)) << "The reconnected driver did not deliver the frame";
}

int CountOpenFileDescriptors() {
    std::unique_ptr<DIR, int (*)(DIR*)> directory(opendir("/proc/self/fd"), closedir);
    if (!directory) {
        return -1;
    }
    int count = 0;
    while (const auto* entry = readdir(directory.get())) {
        if ((std::strcmp(entry->d_name, ".") != 0) && (std::strcmp(entry->d_name, "..") != 0)) {
            ++count;
        }
    }
    return count;
}

class TcpConnectTest : public ::testing::Test {
   protected:
    void TearDown() override {
        if (port_fd_ >= 0) {
            close(port_fd_);
        }
    }

    int port_fd_ = -1;
};

TEST_F(TcpConnectTest, FailedConnectionsDoNotLeakFileDescriptors) {
    port_fd_ = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    ASSERT_GE(port_fd_, 0) << std::strerror(errno);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ASSERT_EQ(bind(port_fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0) << std::strerror(errno);
    socklen_t address_size = sizeof(address);
    ASSERT_EQ(getsockname(port_fd_, reinterpret_cast<sockaddr*>(&address), &address_size), 0) << std::strerror(errno);
    // Keep the port reserved without listening until TearDown(), so every connection is refused.

    fixposition::DriverParams params;
    params.stream_ = "tcpcli://127.0.0.1:" + std::to_string(ntohs(address.sin_port));
    const int before = CountOpenFileDescriptors();
    ASSERT_GE(before, 0) << std::strerror(errno);
    constexpr int ATTEMPTS = 16;
    for (int attempt = 0; attempt < ATTEMPTS; ++attempt) {
        fixposition::FixpositionDriver driver(params);
        EXPECT_FALSE(driver.StartDriver()) << "Attempt " << attempt << " unexpectedly connected";
    }
    const int after = CountOpenFileDescriptors();
    ASSERT_GE(after, 0) << std::strerror(errno);
    EXPECT_EQ(after, before) << ATTEMPTS << " refused connections must not leak descriptors";
}

}  // namespace
