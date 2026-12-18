#include "unistackbot_bus/hardware_config.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"

#include <cassert>
#include <filesystem>
#include <fstream>
#include <iostream>

using namespace unistackbot_bus;

int main(int argc, char ** argv) {
    assert(argc == 2);
    HardwareConfigDocument doc;
    std::string error;
    auto load = [&](const std::string & path) {
        if (!loadHardwareConfigFile(path, doc, error)) throw std::runtime_error(error);
        assert(error.empty());
    };
    for (const auto & [name, counts] : std::vector<std::pair<std::string, std::vector<size_t>>>{
            {"xarm7",{7}}, {"xarm7_dual",{7,7}}, {"piper",{7}}, {"g1",{12,17}}, {"r1_pro",{7,7,4,6}}}) {
        load(std::string(argv[1]) + "/" + name + "/default.yaml");
        assert(doc.buses.size() == counts.size());
        for (size_t i = 0; i < counts.size(); ++i) {
            const auto & raw = doc.buses[i].raw;
            assert(raw.bus == "canfd" && raw.endpoint == "can" + std::to_string(i));
            assert(raw.rate_hz == 500 && raw.joints.size() == counts[i]);
            ResolvedBusTopology out;
            assert(defaultConfigureBus(raw, out, error));
            assert(out.config.thread_priority == 90 && out.config.cpu_affinity == static_cast<int>(2+i));
            for (size_t j = 0; j < counts[i]; ++j) {
                const auto & node = out.config.nodes[j];
                assert(node.id == j+1 && node.can_send_id == j+1 && node.can_recv_id == j+1+(name=="g1"?32:16));
                const bool large = ((name == "xarm7" || name == "xarm7_dual") && j < 3) || (name == "r1_pro" && i == 2)
                    || (name == "g1" && (i == 0 || j < 3));
                assert(node.protocol == (large ? "dm4340" : "dm4310") && node.statemachine == node.protocol);
                assert(node.ratio == 1 && node.params.at("motion") == "true");
                if (name == "xarm7" || name == "xarm7_dual") assert(!node.params.count("max_velocity"));
            }
        }
        std::cout << name << " OK\n";
    }

    std::ofstream("base.yaml") << R"(schema: unistackbot.hardware/2
buses:
  board:
    backend: udp
    connection: {peer_ip: 127.0.0.1, peer_port: 39001, bind_port: 39002}
    protocol: udp_board
    statemachine: udp_board
    board_ctrl_words: [0x04, 0, 0, 0]
    feedback_timeout_s: 0.2
    command_timeout_s: 0.125
    timing_mode: detached
device_profiles:
  motor: {slot_kind: arm_head, gains: {kp: 1, kd: 2, pcl_kp: 3}}
gain_sets:
  pair: {kp: [11, 12], pcl_kp: [4, 5], pcl_kd: [6, 7]}
parts:
  arm:
    enabled: false
    bus: board
    profile: motor
    gain_set: pair
    joint_order: [b, a]
    joints:
      a: {address: {slot_bus: 0, slot_motor: 1}}
      b: {address: {slot_bus: 0, slot_motor: 0}, gains: {kp: 42}, limits: {max_velocity: 2, max_kp: 42, max_kd: 8}}
)";
    const std::string base = "schema: unistackbot.hardware/2\nextends: base.yaml\n";
    std::ofstream("combined.yaml") << base << "limits: {b: {max_velocity: 1}}\n";
    load("combined.yaml");
    const auto & raw = doc.buses.front().raw;
    assert(raw.endpoint == "127.0.0.1:39001:39002" && raw.joints[0].name == "b");
    const auto & params = raw.joints[0].params;
    assert(params.at("max_kp") == "42" && params.at("max_kd") == "8");
    assert(params.at("kp") == "42" && params.at("kd") == "2" && params.at("motion") == "false");
    assert(params.at("max_velocity") == "1" && raw.joints[1].params.at("kp") == "12");
    ResolvedBusTopology out;
    assert(unistackbot_udp_board::configureUdpBoard(raw, out, error));
    const auto & slots = out.config.board_layout.slots;
    assert(out.config.command_timeout_s == 0.125 && out.config.timing_mode == TimingMode::kDetached);
    assert(slots.size() == 2 && slots[0].pcl_kp == 4 && slots[1].pcl_kd == 7 && slots[1].motor == 1);
    assert(out.config.board_ctrl_word[0] == 4 && out.config.board_feedback_timeout_s == 0.2);
    std::cout << "UDP assembly and inheritance OK\n";
    for (const auto patch : {
        "buses: {board: {command_timeout_s: 0}}", "buses: {board: {timing_mode: magic}}",
        "adrc: 1", "buses: {board: {endpoint: bad}}", "buses: {board: {connection: {bind_ip: bad}}}",
        "limits: {b: {max_kp: 41}}", "limits: {b: {max_kd: 5}}", "gain_sets: {pair: {kp: [1]}}", "parts: {other: {bus: board, joints: {a: {}}}}",
        "parts: {arm: {joints: {a: {motion: true}}}}", "parts: {arm: {joints: {a: {address: {id: 256}}}}}",
        "parts: {arm: {enabled: 'false'}}", "buses: {board: {rate_hz: .nan}}",
        "parts: {arm: {joint_order: [b, b]}}", "buses: {board: {board_ctrl_words: [1, 2, 3, 256]}}",
        "device_profiles: {motor: {ratio: -1}}", "limits: {a: {max_velocity: 0}}",
        "parts: {arm: {enabled: false, enabled: true}}"}) {
        std::ofstream("bad.yaml") << base << patch << "\n";
        assert(!loadHardwareConfigFile("bad.yaml", doc, error) && !error.empty());
        assert(doc.buses.size() == 1 && doc.buses.front().name == "board");
    }
    for (const auto schema : {"unistackbot.hardware/2", "unistackbot.hardware/1"}) {
        std::ofstream("parent.yaml") << "schema: " << schema << "\nextends: child.yaml\n";
        std::ofstream("child.yaml") << "schema: unistackbot.hardware/2\nextends: parent.yaml\n";
        assert(!loadHardwareConfigFile("child.yaml", doc, error) && !error.empty());
    }
    std::cout << "negative cases OK\n";
}
