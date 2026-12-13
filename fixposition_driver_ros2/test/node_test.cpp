// Copyright (c) Fixposition AG and contributors. See LICENSE.
#include <arpa/inet.h>
#include <dirent.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <future>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <vector>

#include "fixposition_driver_ros2/fixposition_driver_node.hpp"

namespace fixposition {
using namespace std::chrono_literals;
namespace {
const std::string EOE = "$FP,EOE,1,2342,321247.350000,FUSION*62\r\n";
const std::string STATUS =
    "$FP,ODOMSTATUS,1,2342,321241.350000,2,2,1,1,1,1,,0,,,,,,1,1,3,8,8,3,5,5,,0,6,,,,,,,,,,,,*24\r\n";
const std::string HDT = "$GPHDT,61.7183,T*3F\r\n";

std::string Sentence(const std::string& body) {
    unsigned int checksum = 0;
    for (const char ch : body) {
        checksum ^= ch;
    }
    std::ostringstream out;
    out << '$' << body << '*' << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << checksum << "\r\n";
    return out.str();
}

std::string Odom(const std::string& type, const std::string& position, const std::string& rotation) {
    return Sentence("FP," + type + ",1,2342,321247.350000," + position + "," + rotation +
                    ",1,2,3,4,5,6,0,0,9,4,1,8,8,1,1,4,9,0,0,0,2,3,4,0,0,0,4,5,6,0,0,0");
}
}  // namespace

class DriverNodeTest : public ::testing::Test {
   protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override {
        listener_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        ASSERT_GE(listener_, 0);
        address_.sin_family = AF_INET;
        address_.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        ASSERT_EQ(bind(listener_, reinterpret_cast<sockaddr*>(&address_), sizeof(address_)), 0);
        ASSERT_EQ(listen(listener_, 1), 0);
        socklen_t length = sizeof(address_);
        ASSERT_EQ(getsockname(listener_, reinterpret_cast<sockaddr*>(&address_), &length), 0);
        params_.stream_ = "tcpcli://127.0.0.1:" + std::to_string(ntohs(address_.sin_port));
        params_.reconnect_delay_ = 0.01;
        params_.delay_warning_ = 0;
        params_.output_ns_ = "/test_fp";
        params_.qos_type_ = "default_long";
        params_.messages_ = {"FP_A-EOE"};
        nh_ = std::make_shared<rclcpp::Node>("driver_node_test");
        executor_.add_node(nh_);
    }

    void TearDown() override {
        node_.reset();
        for (const int fd : {peer_, blocker_, listener_}) {
            if (fd >= 0) {
                close(fd);
            }
        }
    }

    template <typename Message>
    void Observe(const std::string& topic, std::vector<Message>& output) {
        subs_.push_back(nh_->create_subscription<Message>(
            params_.output_ns_ + "/" + topic, rclcpp::QoS(rclcpp::KeepLast(10)),
            [&output](typename Message::ConstSharedPtr msg) { output.push_back(*msg); }));
    }

    template <typename Predicate>
    bool Until(Predicate ready) {
        const auto end = std::chrono::steady_clock::now() + 5s;
        while (std::chrono::steady_clock::now() < end) {
            if (ready()) {
                executor_.spin_some();
                return true;
            }
            executor_.spin_once(10ms);
        }
        return false;
    }

    void Accept() {
        pollfd pending{listener_, POLLIN, 0};
        ASSERT_EQ(poll(&pending, 1, 5000), 1);
        peer_ = accept(listener_, nullptr, nullptr);
        ASSERT_GE(peer_, 0);
    }

    void Start(FixpositionDriver::FpaObserver observer = {}) {
        node_ = std::make_unique<FixpositionDriverNode>(nh_, params_);
        if (observer) {
            node_->driver_.AddFpaObserver("FP_A-EOE", std::move(observer));
        }
        ASSERT_TRUE(node_->StartNode());
        ASSERT_NO_FATAL_FAILURE(Accept());
        for (const auto& sub : subs_) {
            ASSERT_TRUE(Until([&] { return sub->get_publisher_count() > 0; })) << sub->get_topic_name();
        }
    }

    void Send(const std::string& data) {
        ASSERT_EQ(send(peer_, data.data(), data.size(), MSG_NOSIGNAL), static_cast<ssize_t>(data.size()));
    }

    void Fin() {
        ASSERT_EQ(shutdown(peer_, SHUT_WR), 0);
        close(peer_);
        peer_ = -1;
    }

    // Match the kernel's actual pending connect, not a delay after FIN or a refused connection.
    ino_t PendingSocket() const {
        std::ostringstream endpoint;
        endpoint << "0100007F:" << std::hex << std::uppercase << std::setw(4) << std::setfill('0')
                 << ntohs(address_.sin_port) << " 02";
        std::ifstream table("/proc/net/tcp");
        std::string line;
        while (std::getline(table, line)) {
            if (line.find(endpoint.str()) != std::string::npos) {
                std::istringstream fields(line);
                std::string ignored;
                // /proc/net/tcp field 10 identifies the socket even if its fd is reused.
                for (int i = 0; i < 9; ++i) {
                    fields >> ignored;
                }
                ino_t inode = 0;
                fields >> inode;
                return inode;
            }
        }
        return 0;
    }

    bool HasSocket(ino_t inode) const {
        std::unique_ptr<DIR, int (*)(DIR*)> fds(opendir("/proc/self/fd"), closedir);
        if (!fds) {
            ADD_FAILURE() << "Cannot inspect process descriptors";
            return false;
        }
        while (const auto* entry = readdir(fds.get())) {
            struct stat info{};
            if (fstatat(dirfd(fds.get()), entry->d_name, &info, 0) == 0 && S_ISSOCK(info.st_mode) &&
                info.st_ino == inode) {
                return true;
            }
        }
        return false;
    }

    int listener_ = -1;
    int peer_ = -1;
    int blocker_ = -1;
    sockaddr_in address_{};
    DriverParams params_;
    std::shared_ptr<rclcpp::Node> nh_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
    std::unique_ptr<FixpositionDriverNode> node_;
};

TEST_F(DriverNodeTest, StopJoinsBeforeDestroyingObserver) {
    std::promise<void> entered;
    std::promise<void> resume;
    std::promise<void> stopping;
    std::atomic<int> calls{0};
    auto token = std::make_shared<int>(42);
    const std::weak_ptr<int> lifetime = token;
    ASSERT_NO_FATAL_FAILURE(Start([&, token](const auto&) {
        ++calls;
        entered.set_value();
        EXPECT_EQ(resume.get_future().wait_for(5s), std::future_status::ready);
        EXPECT_EQ(*token, 42);
    }));
    token.reset();
    ASSERT_NO_FATAL_FAILURE(Send(EOE));
    ASSERT_EQ(entered.get_future().wait_for(5s), std::future_status::ready);
    auto stop = std::async(std::launch::async, [&] {
        stopping.set_value();
        node_->StopNode();
    });
    stopping.get_future().wait();
    EXPECT_EQ(stop.wait_for(100ms), std::future_status::timeout);
    EXPECT_FALSE(lifetime.expired());
    resume.set_value();
    stop.get();
    EXPECT_TRUE(lifetime.expired());
    // Restart the same node. The previous observer must never be called again.
    close(peer_);
    peer_ = -1;
    std::vector<fpmsgs::FpaEoe> seen;
    Observe("fpa/eoe", seen);
    ASSERT_TRUE(node_->StartNode());
    ASSERT_NO_FATAL_FAILURE(Accept());
    ASSERT_TRUE(Until([&] { return subs_.back()->get_publisher_count() > 0; }));
    ASSERT_NO_FATAL_FAILURE(Send(EOE));
    ASSERT_TRUE(Until([&] { return !seen.empty(); }));
    // The prior stop woke the SDK while the callback was blocked, outside the reconnect sleep.
    ASSERT_NO_FATAL_FAILURE(Fin());
    ASSERT_NO_FATAL_FAILURE(Accept());
    ASSERT_NO_FATAL_FAILURE(Send(EOE));
    ASSERT_TRUE(Until([&] { return seen.size() == 2; }));
    node_->StopNode();
    node_->StopNode();
    EXPECT_EQ(calls.load(), 1);
}

TEST_F(DriverNodeTest, CallbackCanRequestStopWhileOwnerJoins) {
    std::promise<void> entered, resume;
    auto token = std::make_shared<int>(42);
    const std::weak_ptr<int> lifetime = token;
    ASSERT_NO_FATAL_FAILURE(Start([&, token](const auto&) {
        entered.set_value();
        EXPECT_EQ(resume.get_future().wait_for(5s), std::future_status::ready);
        node_->StopNode();
        EXPECT_FALSE(lifetime.expired());
        EXPECT_EQ(*token, 42);
    }));
    token.reset();
    ASSERT_NO_FATAL_FAILURE(Send(EOE));
    ASSERT_EQ(entered.get_future().wait_for(5s), std::future_status::ready);
    auto owner = std::async(std::launch::async, [this] { node_->StopNode(); });
    EXPECT_EQ(owner.wait_for(100ms), std::future_status::timeout);
    resume.set_value();
    owner.get();
    EXPECT_TRUE(lifetime.expired());
}

TEST_F(DriverNodeTest, StopCancelsPendingReconnect) {
    ASSERT_NO_FATAL_FAILURE(Start());
    // On Linux a zero backlog holds one completed handshake. Further SYNs wait for us to accept it.
    ASSERT_EQ(listen(listener_, 0), 0);
    blocker_ = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    ASSERT_GE(blocker_, 0);
    ASSERT_EQ(connect(blocker_, reinterpret_cast<sockaddr*>(&address_), sizeof(address_)), 0);
    ASSERT_NO_FATAL_FAILURE(Fin());
    ino_t pending_socket = 0;
    ASSERT_TRUE(Until([&] { return (pending_socket = PendingSocket()) != 0; }));
    ASSERT_TRUE(HasSocket(pending_socket));
    const auto start = std::chrono::steady_clock::now();
    node_->StopNode();
    const auto elapsed = std::chrono::steady_clock::now() - start;
    RecordProperty("stop_us", std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count());
    EXPECT_LT(elapsed, 500ms);
    EXPECT_FALSE(HasSocket(pending_socket));
    EXPECT_EQ(PendingSocket(), 0u);
    ASSERT_NO_FATAL_FAILURE(Accept());
    pollfd pending{listener_, POLLIN, 0};
    EXPECT_EQ(poll(&pending, 1, 100), 0);
}

TEST_F(DriverNodeTest, FusionDisabledKeepsEoeAndNmea) {
    params_.fusion_epoch_ = false;
    params_.nav2_mode_ = true;
    params_.nmea_epoch_ = parser::fpa::FpaEpoch::FUSION;
    std::vector<fpmsgs::FpaEoe> eoes;
    std::vector<fpmsgs::NmeaEpoch> nmea;
    Observe("fpa/eoe", eoes);
    Observe("nmea", nmea);
    ASSERT_NO_FATAL_FAILURE(Start());
    ASSERT_NO_FATAL_FAILURE(Send(EOE));
    ASSERT_TRUE(Until([&] { return !eoes.empty() && !nmea.empty(); }));
    EXPECT_EQ(nh_->count_publishers("/test_fp/fusion"), 0u);
}

TEST_F(DriverNodeTest, ReconnectClearsEpochsAndOriginAndRestoresSmoothEnu) {
    params_.messages_ = {"FP_A-EOE", "FP_A-ODOMSTATUS", "FP_A-IMUBIAS", "FP_A-TF", "FP_A-ODOMSH", "HDT"};
    params_.nmea_epoch_ = parser::fpa::FpaEpoch::FUSION;
    std::vector<fpmsgs::FusionEpoch> fusion;
    std::vector<fpmsgs::NmeaEpoch> nmea;
    std::vector<nav_msgs::msg::Odometry> ecef, enu;
    std::vector<tf2_msgs::msg::TFMessage> statics;
    subs_.push_back(nh_->create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(1).transient_local(),
        [&statics](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) { statics.push_back(*msg); }));
    Observe("fusion", fusion);
    Observe("nmea", nmea);
    Observe("odometry_smooth", ecef);
    Observe("odometry_enu_smooth", enu);
    ASSERT_NO_FATAL_FAILURE(Start());
    const auto origin = Sentence("FP,TF,2,2342,321247.350000,ECEF,ENU0,6378137,0,0,0.5,0.5,0.5,0.5");
    const auto smooth = Odom("ODOMSH", "6378138,2,3", "1,0,0,0");
    const auto bias = Sentence(
        "FP,IMUBIAS,1,2342,321247.000000,2,1,1,3,0.008914,0.019806,0.150631,0.027202,"
        "0.010599,0.011393,0.00001,0.00001,0.00001,0.00001,0.00001,0.00001");
    ASSERT_NO_FATAL_FAILURE(Send(STATUS + bias + HDT + origin + smooth));
    ASSERT_TRUE(Until([&] { return !enu.empty() && !ecef.empty() && !statics.empty(); }));
    ASSERT_NO_FATAL_FAILURE(Fin());
    ASSERT_NO_FATAL_FAILURE(Accept());
    const auto camera = Sentence("FP,TF,2,2342,321247.350000,VRTK,CAM,0,0,0,1,0,0,0");
    ASSERT_NO_FATAL_FAILURE(Send(camera + EOE + smooth + STATUS + HDT + bias + EOE + EOE));
    ASSERT_TRUE(Until([&] { return statics.size() >= 2; }));
    ASSERT_EQ(statics.back().transforms.size(), 1u);
    EXPECT_EQ(statics.back().transforms.front().child_frame_id, "FP_CAM");
    ASSERT_TRUE(Until([&] { return fusion.size() >= 3 && nmea.size() >= 3 && ecef.size() >= 2; }));
    ASSERT_EQ(fusion.size(), 3u);
    EXPECT_FALSE(fusion[0].fpa_odomstatus_avail);
    EXPECT_FALSE(fusion[0].fpa_imubias_avail);
    EXPECT_TRUE(std::isnan(nmea[0].heading));
    EXPECT_TRUE(fusion[1].fpa_odomstatus_avail);
    EXPECT_NEAR(nmea[1].heading, 61.7183, 1e-5);
    EXPECT_TRUE(fusion[1].fpa_imubias_avail);
    EXPECT_FALSE(fusion[2].fpa_odomstatus_avail);
    EXPECT_TRUE(fusion[2].fpa_imubias_avail);
    EXPECT_EQ(enu.size(), 1u);
    ASSERT_NO_FATAL_FAILURE(Send(origin + smooth));
    ASSERT_TRUE(Until([&] { return enu.size() >= 2 && ecef.size() >= 3; }));
    ASSERT_EQ(enu.size(), 2u);
    const auto& local = enu.back();
    EXPECT_EQ(local.header.frame_id, "FP_ENU0");
    EXPECT_DOUBLE_EQ(local.pose.pose.position.x, 2);
    EXPECT_DOUBLE_EQ(local.pose.pose.position.y, 3);
    EXPECT_DOUBLE_EQ(local.pose.pose.position.z, 1);
    EXPECT_DOUBLE_EQ(local.pose.covariance[0], 4);
    EXPECT_DOUBLE_EQ(local.pose.covariance[7], 9);
    EXPECT_DOUBLE_EQ(local.pose.covariance[14], 1);
    EXPECT_DOUBLE_EQ(local.pose.covariance[21], 3);
    EXPECT_DOUBLE_EQ(local.pose.covariance[28], 4);
    EXPECT_DOUBLE_EQ(local.pose.covariance[35], 2);
    EXPECT_EQ(local.twist.covariance, ecef.back().twist.covariance);
    const auto& original = ecef.back();
    EXPECT_EQ(original.header.frame_id, "FP_ECEF");
    EXPECT_DOUBLE_EQ(original.pose.pose.position.x, 6378138);
    EXPECT_DOUBLE_EQ(original.pose.pose.position.y, 2);
    EXPECT_DOUBLE_EQ(original.pose.pose.position.z, 3);
    EXPECT_DOUBLE_EQ(original.pose.covariance[0], 1);
    EXPECT_DOUBLE_EQ(original.pose.covariance[7], 4);
    EXPECT_DOUBLE_EQ(original.pose.covariance[14], 9);
}

TEST_F(DriverNodeTest, DropsMissingImuVectorsButKeepsMeasuredZerosAndAxes) {
    params_.messages_ = {"FP_A-CORRIMU"};
    std::vector<fpmsgs::FpaImu> imu;
    Observe("fpa/corrimu", imu);
    ASSERT_NO_FATAL_FAILURE(Start());
    const std::string missing =
        "$FP,CORRIMU,2,2438,501103.343301,0.948521,-0.042478,9.816407,0.000228,,0.000091,1,1,*4E\r\n";
    const std::string prefix = "FP,CORRIMU,2,2438,501103.343301,";
    ASSERT_NO_FATAL_FAILURE(Send(missing + Sentence(prefix + "1,,3,1,2,3,1,1,") +
                                 Sentence(prefix + "0,0,0,0,0,0,1,1,") + Sentence(prefix + "1,-2,3,-4,5,-6,1,1,")));
    ASSERT_TRUE(Until([&] { return !imu.empty() && imu.back().data.angular_velocity.z == -6; }));
    ASSERT_EQ(imu.size(), 2u);
    const auto& zero = imu.front().data;
    EXPECT_EQ(zero.angular_velocity.x, 0);
    EXPECT_EQ(zero.angular_velocity.y, 0);
    EXPECT_EQ(zero.angular_velocity.z, 0);
    const auto& full = imu.back().data;
    EXPECT_EQ(full.linear_acceleration.x, 1);
    EXPECT_EQ(full.linear_acceleration.y, -2);
    EXPECT_EQ(full.linear_acceleration.z, 3);
    EXPECT_EQ(full.angular_velocity.x, -4);
    EXPECT_EQ(full.angular_velocity.y, 5);
    EXPECT_EQ(full.angular_velocity.z, -6);
}

TEST_F(DriverNodeTest, InvalidRotationNeverPublishesStandardPose) {
    params_.messages_ = {"FP_A-ODOMENU", "FP_A-ODOMSH", "FP_A-ODOMETRY", "FP_A-EOE"};
    std::vector<nav_msgs::msg::Odometry> poses;
    std::vector<fpmsgs::FpaOdomenu> native;
    std::vector<fpmsgs::FusionEpoch> epochs;
    Observe("odometry_enu", poses);
    Observe("fpa/odomenu", native);
    Observe("fusion", epochs);
    ASSERT_NO_FATAL_FAILURE(Start());
    const auto bad = Sentence(
        "FP,ODOMETRY,2,2342,321247.350000,3,4,5,2,0,0,0,"
        "1,2,3,4,5,6,0,0,9,4,1,8,8,1,1,4,9,0,0,0,2,3,4,0,0,0,4,5,6,0,0,0,v1");
    ASSERT_NO_FATAL_FAILURE(Send(Odom("ODOMENU", "3,4,5", "0,0,0,0") + Odom("ODOMSH", "3,4,5", "1.000003,0,0,0") + bad +
                                 EOE + Odom("ODOMENU", "3,4,5", "1,0,0,0") + Odom("ODOMENU", "3,4,5", "0,0,0,1") +
                                 EOE));
    ASSERT_TRUE(Until([&] {
        return !poses.empty() && poses.back().pose.pose.orientation.z == 1 && !native.empty() &&
               native.back().pose.pose.orientation.z == 1 && epochs.size() == 2;
    }));
    EXPECT_FALSE(epochs.front().fpa_odomenu_avail);
    EXPECT_FALSE(epochs.front().fpa_odomsh_avail);
    EXPECT_FALSE(epochs.front().fpa_odometry_avail);
    EXPECT_TRUE(epochs.back().fpa_odomenu_avail);
    ASSERT_EQ(native.size(), 2u);
    ASSERT_EQ(poses.size(), 2u);
    for (const auto& pose : poses) {
        EXPECT_EQ(pose.pose.pose.position.x, 3);
        EXPECT_EQ(pose.pose.pose.position.y, 4);
        EXPECT_EQ(pose.pose.pose.position.z, 5);
        EXPECT_EQ(pose.twist.twist.linear.y, 2);
        EXPECT_EQ(pose.pose.covariance[7], 4);
        EXPECT_EQ(pose.twist.covariance[14], 6);
    }
}

TEST_F(DriverNodeTest, RejectsNonUnitTfBeforeBroadcastAndEulerConversion) {
    params_.messages_ = {"FP_A-TF"};
    std::vector<geometry_msgs::msg::Vector3Stamped> angles;
    Observe("imu_ypr", angles);
    ASSERT_NO_FATAL_FAILURE(Start());
    const std::string tf = "FP,TF,2,2342,321247.350000,POI,IMUH,0,0,0,";
    ASSERT_NO_FATAL_FAILURE(
        Send(Sentence(tf + "2,0,0,0") + Sentence(tf + "0,0,0,0") + Sentence(tf + "0.707107,0.707107,0,0")));
    ASSERT_TRUE(Until([&] { return !angles.empty() && std::abs(angles.back().vector.z) > 1; }));
    EXPECT_EQ(angles.size(), 1u);
}
}  // namespace fixposition
