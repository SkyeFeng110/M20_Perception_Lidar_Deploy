#include "staircase_preflight_health.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <cstdlib>
#include <iostream>

// No robot interface, /JOINTS_CMD publisher or hardware initialization.
int main(int argc, char** argv) {
    rclcpp::init(argc,argv);
    auto node=std::make_shared<rclcpp::Node>("m20_staircase_readonly_probe");
    const char* env=std::getenv("M20_V11_FEATURE_CONTRACT");
    if (!env) { std::cerr << "M20_V11_FEATURE_CONTRACT required\n"; return 2; }
    const std::string contract=env;
    m20::v11::ObservationStore store(m20::v11::ObservationSource::Staircase);
    m20::v11::PreflightHealth health;
    const auto monotonic=[] { return std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count(); };
    unsigned received=0,accepted=0,flat_scan_packets=0;
    auto subscription=node->create_subscription<std_msgs::msg::String>(
        "/M20_V11_STAIRCASE_PACKET",rclcpp::QoS(2).best_effort(),
        [&](const std_msgs::msg::String::SharedPtr msg) {
            ++received;
            const double wall=std::chrono::duration<double>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            const double mono=monotonic();
            const bool unique=node->count_publishers("/M20_V11_STAIRCASE_PACKET")==1;
            // Check the old source before a recovering packet replaces it.
            health.Observe(store.Read(mono),mono,unique);
            const bool ok=store.UpdatePacket(msg->data,contract,wall,mono,unique);
            if(ok)++accepted;
            if(ok&&store.Read(mono).flat_scan.available)++flat_scan_packets;
            health.Packet(ok,store.Read(mono),mono,unique);
        });
    const auto end=std::chrono::steady_clock::now()+std::chrono::seconds(20);
    while(rclcpp::ok()&&std::chrono::steady_clock::now()<end) {
        const double before=monotonic();
        health.Observe(store.Read(before),before,
            node->count_publishers("/M20_V11_STAIRCASE_PACKET")==1);
        rclcpp::spin_some(node);
        const double now=monotonic();
        health.Observe(store.Read(now),now,
            node->count_publishers("/M20_V11_STAIRCASE_PACKET")==1);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const double mono=std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const bool unique=node->count_publishers("/M20_V11_STAIRCASE_PACKET")==1;
    health.Observe(store.Read(mono),mono,unique);
    const bool passed=rclcpp::ok()&&received>=100&&accepted==received&&flat_scan_packets==accepted&&health.healthy();
    std::cout << "STAIRCASE_READONLY=" << (passed?"PASS":"FAIL")
              << " received=" << received << " accepted=" << accepted
              << " publishers=" << node->count_publishers("/M20_V11_STAIRCASE_PACKET")
              << " continuous_health=" << (health.healthy()?"PASS":"FAIL")
              << " flat_scan_packets=" << flat_scan_packets
              << " health_checks=" << health.checks()
              << " first_failure=" << (health.failed()?health.reason():"none")
              << " first_failure_mono=" << health.first_failure_mono()
              << " scope=no_joint_commands\n";
    rclcpp::shutdown();return passed&&unique?0:1;
}
