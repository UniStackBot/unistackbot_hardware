#include "unistackbot_bus/hardware_config.hpp"

#include <yaml-cpp/yaml.h>
#include <arpa/inet.h>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace unistackbot_bus {
namespace {
namespace fs = std::filesystem;
using YAML::Node;
using Params = std::unordered_map<std::string, std::string>;
using Keys = std::initializer_list<std::string_view>;

void require(bool ok, const std::string & message) {
    if (!ok) throw std::invalid_argument(message);
}

std::string text(const Node & n, const std::string & key) {
    require(n.IsScalar() && n.Scalar().find_first_not_of(" \t\n") != std::string::npos,
            key + ": expected nonempty string");
    if (n.Tag() == "?") {
        double value;
        bool flag;
        require(!YAML::convert<double>::decode(n, value) && !YAML::convert<bool>::decode(n, flag),
                key + ": expected string");
    }
    return n.Scalar();
}

void keys(const Node & n, const std::string & path, Keys allowed = {}) {
    require(n.IsMap(), path + ": expected mapping");
    std::set<std::string> seen;
    for (const auto & item : n) {
        const auto k = text(item.first, path);
        require(seen.insert(k).second, path + ": duplicate key " + k);
        require(!allowed.size() || std::find(allowed.begin(), allowed.end(), k) != allowed.end(),
                path + ": unknown key " + k);
    }
}

Node section(const Node & n, const std::string & key) {
    if (!n[key]) return Node(YAML::NodeType::Map);
    keys(n[key], key);
    return n[key];
}

std::string choice(const Node & n, const std::string & key, Keys allowed) {
    const auto s = text(n, key);
    require(std::find(allowed.begin(), allowed.end(), s) != allowed.end(), key + ": invalid " + s);
    return s;
}

bool boolean(const Node & n, const std::string & key, bool fallback) {
    if (!n[key]) return fallback;
    const auto v = n[key];
    bool b;
    require(v.Tag() == "?" && YAML::convert<bool>::decode(v, b) && v.Scalar().size() > 1,
            key + ": expected boolean");
    return b;
}

std::string integer(const Node & n, const std::string & key, int64_t lo, int64_t hi) {
    int64_t v;
    require(n.IsScalar() && n.Tag() == "?" && YAML::convert<int64_t>::decode(n, v) && v >= lo && v <= hi,
            key + ": expected integer in [" + std::to_string(lo) + "," + std::to_string(hi) + "]");
    return std::to_string(v);
}

double number(const Node & n, const std::string & key, double min = -std::numeric_limits<double>::max()) {
    double value;
    require(n.IsScalar() && n.Tag() == "?" && YAML::convert<double>::decode(n, value)
            && std::isfinite(value) && value >= min, key + ": invalid number");
    return value;
}

std::string decimal(double value) {
    char buf[64];
    const auto end = std::to_chars(buf, buf + sizeof(buf), value);
    return std::string(buf, end.ptr);
}

std::string positive(const Node & n, const std::string & key) {
    const auto v = number(n, key);
    require(v > 0, key + ": must be positive");
    return decimal(v);
}

fs::path resolve(const fs::path & directory, const std::string & value) {
    if (value.rfind("package://", 0) != 0) return fs::canonical(directory / value);
    const fs::path rel(value.substr(10));
    require(!rel.empty() && !rel.is_absolute() && std::find(rel.begin(), rel.end(), "..") == rel.end(),
            "invalid package URI " + value);
    for (const char * key : {"COLCON_PREFIX_PATH", "CMAKE_PREFIX_PATH", "AMENT_PREFIX_PATH"}) {
        const auto env = std::getenv(key);
        if (!env) continue;
        std::istringstream input(env);
        for (std::string prefix; std::getline(input, prefix, ':'); ) {
            const auto path = fs::path(prefix) / "share" / rel;
            if (!prefix.empty() && fs::is_regular_file(path)) return fs::canonical(path);
        }
    }
    throw std::invalid_argument("package file not found: " + value);
}

// Keep the parent's bus/part order. Lists and scalars replace the inherited value.
Node merge(const Node & base, const Node & patch) {
    if (!base.IsMap() || !patch.IsMap()) return YAML::Clone(patch);
    Node out = YAML::Clone(base);
    for (const auto & item : patch) {
        const auto k = item.first.Scalar();
        out[k] = base[k] ? merge(base[k], item.second) : YAML::Clone(item.second);
    }
    return out;
}

void uniqueKeys(const Node & n, unsigned depth = 0) {
    require(depth < 64, "recursive or too deeply nested YAML");
    if (n.IsMap()) {
        keys(n, "hardware");
        for (const auto & item : n) uniqueKeys(item.second, depth + 1);
    } else if (n.IsSequence()) {
        for (const auto & item : n) uniqueKeys(item, depth + 1);
    }
}

Node document(const fs::path & path, std::set<fs::path> & seen) {
    require(seen.insert(path).second, "cyclic extends: " + path.string());
    const auto docs = YAML::LoadAllFromFile(path.string());
    require(docs.size() == 1, "expected one YAML document");
    Node doc = docs.front();
    uniqueKeys(doc);
    keys(doc, "hardware", {"schema","extends","buses","device_profiles","gain_sets","parts",
                           "limits","allow_exceed_urdf","xacro_args"});
    require(text(doc["schema"], "schema") == "unistackbot.hardware/2", "expected unistackbot.hardware/2");
    for (auto item : section(doc, "buses")) {
        auto b = item.second;
        if (b.IsMap() && b["board_layout_file"]) {
            b["board_layout_file"] = resolve(path.parent_path(), text(b["board_layout_file"], "board_layout_file")).string();
        }
    }
    if (!doc["extends"]) return doc;
    const auto parent = resolve(path.parent_path(), text(doc["extends"], "extends"));
    doc.remove("extends");
    return merge(document(parent, seen), doc);
}

RawBusSpec busSpec(const Node & b, const std::string & name) {
    keys(b, name, {"backend","endpoint","connection","protocol","statemachine","rate_hz","wait_ready_s",
                   "timing_mode","command_timeout_s","baudrate","stale_cycles","feedback_timeout_s","board_ctrl_words","board_layout_file",
                   "export_bus_state","scheduling"});
    RawBusSpec raw;
    auto & p = raw.bus_params;
    raw.bus = p["bus"] = choice(b["backend"], "backend", {"canfd","serial","udp"});
    require(bool(b["endpoint"]) != bool(b["connection"]), name + ": specify endpoint XOR connection");
    if (raw.bus != "udp") {
        for (const auto k : {"connection","feedback_timeout_s","board_ctrl_words","board_layout_file"})
            require(!b[k], name + ": UDP only: " + k);
    }
    if (b["endpoint"]) raw.endpoint = text(b["endpoint"], "endpoint");
    else {
        const auto c = b["connection"];
        keys(c, "connection", {"peer_ip","peer_port","bind_port"});
        const auto ip = text(c["peer_ip"], "peer_ip");
        in_addr addr{};
        require(inet_pton(AF_INET, ip.c_str(), &addr) == 1, "invalid peer_ip");
        const auto peer = integer(c["peer_port"], "peer_port", 1, 65535);
        raw.endpoint = ip + ":" + peer + ":" + (c["bind_port"] ? integer(c["bind_port"], "bind_port", 1, 65535) : peer);
    }
    p["endpoint"] = raw.endpoint;
    if (b["protocol"]) raw.protocol = p["protocol"] = text(b["protocol"], "protocol");
    if (b["statemachine"]) raw.statemachine = p["statemachine"] = text(b["statemachine"], "statemachine");
    raw.rate_hz = b["rate_hz"] ? number(b["rate_hz"], "rate_hz") : 500;
    require(raw.rate_hz > 0, "rate_hz must be positive");
    p["rate_hz"] = decimal(raw.rate_hz);
    p["wait_ready_s"] = b["wait_ready_s"] ? decimal(number(b["wait_ready_s"], "wait_ready_s", 0)) : "3";
    p["export_bus_state"] = boolean(b, "export_bus_state", false) ? "true" : "false";
    p["allow_legacy_motion_params"] = "true";
    if (b["baudrate"]) p["baudrate"] = integer(b["baudrate"], "baudrate", 1, INT32_MAX);
    if (b["command_timeout_s"]) p["command_timeout_s"] = positive(b["command_timeout_s"], "command_timeout_s");
    if (b["timing_mode"]) p["timing_mode"] = choice(b["timing_mode"], "timing_mode",
        {"detached", "time_grid", "phase_lock", "hardware_paced"});
    if (b["stale_cycles"]) p["stale_cycles"] = integer(b["stale_cycles"], "stale_cycles", 1, INT64_MAX);
    if (b["feedback_timeout_s"]) p["board_feedback_timeout_s"] = positive(b["feedback_timeout_s"], "feedback_timeout_s");
    if (b["board_layout_file"]) p["board_layout_file"] = text(b["board_layout_file"], "board_layout_file");
    if (b["board_ctrl_words"]) {
        const auto words = b["board_ctrl_words"];
        require(words.IsSequence() && words.size() == 4, "board_ctrl_words: expected four bytes");
        std::ostringstream out;
        for (size_t i = 0; i < 4; ++i)
            out << (i ? ",0x" : "0x") << std::hex << std::setfill('0') << std::setw(2)
                << std::stoi(integer(words[i], "board_ctrl_words", 0, 255));
        p["board_ctrl_words"] = out.str();
    }
    const auto scheduling = section(b, "scheduling");
    keys(scheduling, "scheduling", {"thread_priority","cpu_affinity"});
    for (const auto & item : scheduling) {
        const auto k = item.first.Scalar();
        p[k] = integer(item.second, k, INT32_MIN, INT32_MAX);
    }
    return raw;
}

void limits(const Node & n) {
    keys(n, "limits", {"min","max","max_velocity","max_effort","max_step_delta","max_kp","max_kd","allow_exceed_urdf"});
    boolean(n, "allow_exceed_urdf", false);
    for (const auto k : {"min","max"}) if (n[k]) number(n[k], k);
    if (n["min"] && n["max"]) require(number(n["min"], "min") < number(n["max"], "max"), "min >= max");
    for (const auto k : {"max_velocity","max_step_delta"}) if (n[k]) positive(n[k], k);
    for (auto k : {"max_kp","max_kd"}) if (n[k]) number(n[k], k, 0);
    if (n["max_effort"]) number(n["max_effort"], "max_effort", 0);
}

void gain(Params & p, const std::string & key, const Node & value) {
    const bool slot = key.rfind("pcl_", 0) == 0;
    const double v = number(value, key);
    require(v >= 0, key + ": negative gain");
    p[slot ? "slot_" + key : key] = decimal(v);
}

void gains(Params & p, const Node & n) {
    keys(n, "gains", {"kp","kd","pcl_kp","pcl_kd"});
    for (const auto & kv : n) gain(p, kv.first.Scalar(), kv.second);
}

void device(Params & p, const Node & n) {
    if (n["ratio"]) p["ratio"] = decimal(number(n["ratio"], "ratio", 0));
    if (n["disabled_policy"])
        p["disabled_policy"] = choice(n["disabled_policy"], "disabled_policy", {"hold_position","stop"});
}

void slot(Params & p, const Node & n) {
    if (n["slot_kind"])
        p["slot_kind"] = choice(n["slot_kind"], "slot_kind", {"arm_head","wheel_drive","steer","lift"});
}

void address(Params & p, const Node & n) {
    keys(n, "address", {"id","can_send_id","can_recv_id","slot_kind","slot_bus","slot_motor","direction","rx_extra_sign"});
    slot(p, n);
    for (const auto k : {"id","slot_bus","slot_motor"})
        if (n[k]) p[std::string_view(k) == "id" ? "node_id" : k] = integer(n[k], k, 0, 255);
    for (const auto k : {"can_send_id","can_recv_id"})
        if (n[k]) p[k] = integer(n[k], k, 0, UINT32_MAX);
    for (const auto k : {"direction","rx_extra_sign"})
        if (n[k]) p[std::string("slot_") + k] = decimal(number(n[k], k));
}

HardwareConfigDocument compile(const Node & doc) {
    boolean(doc, "allow_exceed_urdf", false);
    for (const auto & kv : section(doc, "xacro_args"))
        require(kv.second.IsScalar(), "xacro_args: expected scalar");
    const auto global = section(doc, "limits");
    for (const auto & kv : global) limits(kv.second);
    HardwareConfigDocument result;
    std::map<std::string, size_t> index;
    for (const auto & kv : section(doc, "buses")) {
        const auto name = kv.first.Scalar();
        index.emplace(name, result.buses.size());
        result.buses.push_back({name, busSpec(kv.second, name)});
    }
    std::map<std::string, Params> profiles;
    for (const auto & kv : section(doc, "device_profiles")) {
        const auto name = kv.first.Scalar();
        const auto n = kv.second;
        keys(n, name, {"protocol","statemachine","ratio","disabled_policy","slot_kind","gains"});
        auto & p = profiles[name];
        for (const auto k : {"protocol","statemachine"}) if (n[k]) p[k] = text(n[k], k);
        device(p, n);
        slot(p, n);
        gains(p, section(n, "gains"));
    }
    const auto sets = section(doc, "gain_sets");
    for (const auto & kv : sets) {
        keys(kv.second, kv.first.Scalar(), {"kp","kd","pcl_kp","pcl_kd"});
        for (const auto & column : kv.second) {
            require(column.second.IsSequence(), "gain_sets: expected list");
            Params checked;
            for (const auto & v : column.second) gain(checked, column.first.Scalar(), v);
        }
    }
    std::set<std::string> names;
    for (const auto & kv : section(doc, "parts")) {
        const auto part = kv.second;
        const auto label = kv.first.Scalar();
        keys(part, label, {"enabled","bus","profile","gain_set","joint_order","joints"});
        const auto axes = section(part, "joints");
        const bool enabled = boolean(part, "enabled", true);
        const auto bus = part["bus"] ? text(part["bus"], "bus") : "";
        require((bus.empty() && axes.size() == 0) || index.count(bus), label + ": unknown bus " + bus);
        const auto profile = part["profile"] ? text(part["profile"], "profile") : "";
        require(profile.empty() || profiles.count(profile), label + ": unknown profile " + profile);
        std::vector<std::string> order;
        if (part["joint_order"]) {
            require(part["joint_order"].IsSequence(), label + ": joint_order must be a list");
            for (const auto & joint : part["joint_order"]) order.push_back(text(joint, "joint_order"));
            require(order.size() == axes.size(), label + ": joint_order size mismatch");
        } else {
            for (const auto & axis : axes) order.push_back(axis.first.Scalar());
        }
        Node table(YAML::NodeType::Map);
        if (part["gain_set"]) {
            const auto key = text(part["gain_set"], "gain_set");
            require(part["joint_order"] && sets[key], label + ": gain_set requires joint_order and known set");
            table = sets[key];
            for (const auto & col : table)
                require(!col.second.size() || col.second.size() == order.size(), label + ": gain_set length mismatch");
        }
        for (size_t i = 0; i < order.size(); ++i) {
            const auto & name = order[i];
            require(axes[name] && names.insert(name).second, label + ": duplicate or unknown joint " + name);
            const auto axis = axes[name];
            keys(axis, name, {"profile","motion","disabled_policy","ratio","address","gains","limits"});
            const auto key = axis["profile"] ? text(axis["profile"], "profile") : profile;
            require(key.empty() || profiles.count(key), name + ": unknown profile " + key);
            RawJointSpec joint{name, {}};
            auto & p = joint.params;
            if (!key.empty()) p = profiles.at(key);
            const bool motion = boolean(axis, "motion", enabled);
            require(enabled || !motion, name + ": motion=true in disabled part");
            p["motion"] = motion ? "true" : "false";
            device(p, axis);
            address(p, section(axis, "address"));
            for (const auto & col : table)
                if (col.second.size()) gain(p, col.first.Scalar(), col.second[i]);
            gains(p, section(axis, "gains"));
            const auto local = section(axis, "limits");
            limits(local);
            const auto effective = global[name] ? merge(local, global[name]) : local;
            limits(effective);
            for (std::string key : {"kp","kd"}) {
                const auto bound = "max_" + key;
                if (!effective[bound]) continue;
                const double cap = number(effective[bound], bound, 0);
                p[bound] = decimal(cap);
                for (const auto & k : {key, "slot_pcl_" + key})
                    require(!p.count(k) || std::stod(p.at(k)) <= cap, name + ": gain exceeds " + bound);
            }
            if (effective["max_velocity"]) p["max_velocity"] = positive(effective["max_velocity"], "max_velocity");
            result.buses[index.at(bus)].raw.joints.push_back(std::move(joint));
        }
    }
    auto & entries = result.buses;
    entries.erase(std::remove_if(entries.begin(), entries.end(), [](const auto & entry) {
        return entry.raw.joints.empty() && !entry.raw.bus_params.count("board_layout_file");
    }), entries.end());
    require(!entries.empty(), "no connected buses or board inventory");
    return result;
}
}  // namespace

bool loadHardwareConfigFile(const std::string & path, HardwareConfigDocument & out, std::string & error) {
    try {
        std::set<fs::path> seen;
        out = compile(document(resolve(fs::current_path(), path), seen));
        error.clear();
        return true;
    } catch (const std::exception & e) {
        error = path + ": " + e.what();
        return false;
    }
}
}  // namespace unistackbot_bus
