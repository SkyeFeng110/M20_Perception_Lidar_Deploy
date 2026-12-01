// Run only in an isolated network namespace with loopback UP.
// No robot interface, ROS node, or joint publisher is constructed.
#define main existing_parser_tests
#include "gamepad_parse_test.cpp"
#undef main
#include <poll.h>

static void Check(bool ok, const char* why) {
    if (!ok) throw std::runtime_error(why);
}
static bool Ready(int fd, int ms = 250) {
    pollfd p{fd, POLLIN, 0}; return poll(&p, 1, ms) > 0;
}
int main() {
    try {
        setenv("M20_GAMEPAD_TRANSPORT", "passive", 1);
        setenv("M20_GAMEPAD_INTERFACE", "lo", 1);
        int vendor = socket(AF_INET, SOCK_DGRAM, 0);
        sockaddr_in destination{};
        destination.sin_family = AF_INET;
        destination.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        destination.sin_port = htons(30000);
        Check(bind(vendor, reinterpret_cast<sockaddr*>(&destination), sizeof(destination)) == 0,
              "vendor bind failed");
        GamepadInterface gamepad(RobotName::M20);
        MotionStateFeedback feedback;
        gamepad.SetMotionStateFeedback(&feedback);
        UdpServer server(&gamepad);
        int client = socket(AF_INET, SOCK_DGRAM, 0);
        int no_checksum = 1; setsockopt(client, SOL_SOCKET, SO_NO_CHECK, &no_checksum, sizeof(no_checksum));
        auto send = [&](const std::string& body) {
            const auto packet = MakePacket(body);
            Check(sendto(client, packet.data(), packet.size(), 0,
                         reinterpret_cast<sockaddr*>(&destination), sizeof(destination)) == ssize_t(packet.size()), "send failed");
            Check(Ready(vendor), "vendor missed packet");
            char buf[4096]; recv(vendor, buf, sizeof(buf), 0);
        };
        send(R"({"PatrolDevice":{"Type":100,"Command":100,"Items":{}}})");
        Check(!Ready(client), "candidate duplicated vendor heartbeat reply");
        // Inject a parseable private command with a deliberately bad nonzero
        // UDP checksum. Neither the vendor UDP stack nor the passive parser
        // may accept it. This runs only inside the isolated namespace.
        auto bad_payload = MakePacket(R"({"PatrolDevice":{"Type":1101,"Command":12,"Items":{"KeyList":["G20_KEY_R2"]}}})");
        sockaddr_in client_address{}; socklen_t client_size = sizeof(client_address);
        Check(getsockname(client, reinterpret_cast<sockaddr*>(&client_address), &client_size) == 0, "client address");
        std::vector<unsigned char> bad(8 + bad_payload.size(), 0);
        uint16_t udp_length = htons(bad.size());
        std::memcpy(bad.data(), &client_address.sin_port, 2);
        std::memcpy(bad.data() + 2, &destination.sin_port, 2);
        std::memcpy(bad.data() + 4, &udp_length, 2);
        std::memcpy(bad.data() + 8, bad_payload.data(), bad_payload.size());
        unsigned char pseudo[8];
        std::memcpy(pseudo, &destination.sin_addr, 4);
        std::memcpy(pseudo + 4, &destination.sin_addr, 4);
        unsigned good_sum = (~GamepadPacketTap::Sum(bad.data(), bad.size(),
            GamepadPacketTap::Sum(pseudo, 8, IPPROTO_UDP + bad.size()))) & 0xffff;
        unsigned bad_sum = good_sum ^ 1;
        if (!bad_sum) bad_sum = 2;
        bad[6] = bad_sum >> 8; bad[7] = bad_sum & 255;
        int raw = socket(AF_INET, SOCK_RAW, IPPROTO_UDP);
        Check(raw >= 0, "raw bad-packet socket");
        sockaddr_in raw_target = destination; raw_target.sin_port = 0;
        Check(sendto(raw, bad.data(), bad.size(), 0, reinterpret_cast<sockaddr*>(&raw_target), sizeof(raw_target)) == ssize_t(bad.size()), "bad packet injection");
        close(raw);
        Check(!Ready(vendor) && !Ready(client), "corrupt command reached vendor or generated candidate ACK");
        send(R"({"PatrolDevice":{"Type":1101,"Command":12,"Items":{"KeyList":["G20_KEY_R2"]}}})");
        Check(Ready(client), "private R2 acknowledgement missing");
        char response[4096]; sockaddr_in peer{}; socklen_t size = sizeof(peer);
        auto count = recvfrom(client, response, sizeof(response), 0, reinterpret_cast<sockaddr*>(&peer), &size);
        Check(count > 16 && ntohs(peer.sin_port) == 30000, "private reply source incorrect");
        Check(std::string(response + 16, count - 16).find("\"ErrorCode\":0") != std::string::npos,
              "private key was rejected");
        // Rejected APDU must not produce a raw acknowledgement.
        send(R"({"PatrolDevice":{"Type":999,"Command":999,"Items":{}}})");
        Check(!Ready(client), "candidate replied to nonprivate packet");
        close(client); close(vendor);
        std::cout << "passive_end_to_end=PASS vendor_all_valid_packets=PASS checksum_corruption_rejected=PASS heartbeat_reply_silent=PASS private_r2_ack=PASS no_joint_commands=true\n";
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
