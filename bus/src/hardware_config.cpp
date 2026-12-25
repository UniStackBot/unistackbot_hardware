#include "unistackbot_bus/hardware_config.hpp"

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

#include <arpa/inet.h>
#include <yaml-cpp/yaml.h>

namespace unistackbot_bus
{
namespace
{
namespace fs = std::filesystem;
using YAML::Node;
using Params = std::unordered_map<std::string, std::string>;
using Keys = std::initializer_list<std::string_view>;

void require(bool ok, const std::string & message)
{
	if (!ok)
	{
		throw std::invalid_argument(message);
	}
}

std::string text(const Node & config, const std::string & key)
{
	require(config.IsScalar() && config.Scalar().find_first_not_of(" \t\n") != std::string::npos, key + ": expected nonempty string");
	if (config.Tag() == "?")
	{
		double value;
		bool flag;
		require(!YAML::convert<double>::decode(config, value) && !YAML::convert<bool>::decode(config, flag), key + ": expected string");
	}
	return config.Scalar();
}

void keys(const Node & config, const std::string & path, Keys allowed = {})
{
	require(config.IsMap(), path + ": expected mapping");
	std::set<std::string> seen;
	for (const auto & item : config)
	{
		const std::string field = text(item.first, path);
		require(seen.insert(field).second, path + ": duplicate key " + field);
		require(!allowed.size() || std::find(allowed.begin(), allowed.end(), field) != allowed.end(), path + ": unknown key " + field);
	}
}

Node section(const Node & config, const std::string & key)
{
	if (!config[key])
	{
		return Node(YAML::NodeType::Map);
	}
	keys(config[key], key);
	return config[key];
}

std::string choice(const Node & config, const std::string & key, Keys allowed)
{
	const std::string selected = text(config, key);
	require(std::find(allowed.begin(), allowed.end(), selected) != allowed.end(), key + ": invalid " + selected);
	return selected;
}

bool boolean(const Node & config, const std::string & key, bool fallback)
{
	if (!config[key])
	{
		return fallback;
	}
	const Node setting = config[key];
	bool enabled;
	require(setting.Tag() == "?" && YAML::convert<bool>::decode(setting, enabled) && setting.Scalar().size() > 1, key + ": expected boolean");
	return enabled;
}

std::string integer(const Node & config, const std::string & key, int64_t minimum, int64_t maximum)
{
	int64_t value;
	require(
		config.IsScalar() && config.Tag() == "?" && YAML::convert<int64_t>::decode(config, value) && value >= minimum && value <= maximum,
		key + ": expected integer in [" + std::to_string(minimum) + "," + std::to_string(maximum) + "]");
	return std::to_string(value);
}

double number(const Node & config, const std::string & key, double min = -std::numeric_limits<double>::max())
{
	double value;
	require(config.IsScalar() && config.Tag() == "?" && YAML::convert<double>::decode(config, value) && std::isfinite(value) && value >= min, key + ": invalid number");
	return value;
}

std::string decimal(double value)
{
	char number_storage[64];
	const auto end = std::to_chars(number_storage, number_storage + sizeof(number_storage), value);
	return std::string(number_storage, end.ptr);
}

std::string positive(const Node & config, const std::string & key)
{
	const double value = number(config, key);
	require(value > 0, key + ": must be positive");
	return decimal(value);
}

fs::path resolve(const fs::path & directory, const std::string & value)
{
	if (value.rfind("package://", 0) != 0)
	{
		return fs::canonical(directory / value);
	}
	const fs::path rel(value.substr(10));
	require(!rel.empty() && !rel.is_absolute() && std::find(rel.begin(), rel.end(), "..") == rel.end(), "invalid package URI " + value);
	for (const char * key : {"COLCON_PREFIX_PATH", "CMAKE_PREFIX_PATH", "AMENT_PREFIX_PATH"})
	{
		char * const env = std::getenv(key);
		if (!env)
		{
			continue;
		}
		std::istringstream input(env);
		for (std::string prefix; std::getline(input, prefix, ':');)
		{
			const fs::path path = fs::path(prefix) / "share" / rel;
			if (!prefix.empty() && fs::is_regular_file(path))
			{
				return fs::canonical(path);
			}
		}
	}
	throw std::invalid_argument("package file not found: " + value);
}

// Keep the parent's bus/part order. Lists and scalars replace the inherited value.
Node merge(const Node & base, const Node & patch)
{
	if (!base.IsMap() || !patch.IsMap())
	{
		return YAML::Clone(patch);
	}
	Node out = YAML::Clone(base);
	for (const auto & item : patch)
	{
		const std::string field = item.first.Scalar();
		out[field] = base[field] ? merge(base[field], item.second) : YAML::Clone(item.second);
	}
	return out;
}

void uniqueKeys(const Node & config, unsigned depth = 0)
{
	require(depth < 64, "recursive or too deeply nested YAML");
	if (config.IsMap())
	{
		keys(config, "hardware");
		for (const auto & item : config)
		{
			uniqueKeys(item.second, depth + 1);
		}
	}
	else if (config.IsSequence())
	{
		for (const auto & item : config)
		{
			uniqueKeys(item, depth + 1);
		}
	}
}

Node document(const fs::path & path, std::set<fs::path> & seen)
{
	require(seen.insert(path).second, "cyclic extends: " + path.string());
	const std::vector<Node> docs = YAML::LoadAllFromFile(path.string());
	require(docs.size() == 1, "expected one YAML document");
	Node doc = docs.front();
	uniqueKeys(doc);
	keys(doc, "hardware", {"schema", "extends", "buses", "device_profiles", "gain_sets", "parts", "limits", "allow_exceed_urdf", "xacro_args"});
	require(text(doc["schema"], "schema") == "unistackbot.hardware/2", "expected unistackbot.hardware/2");
	for (auto item : section(doc, "buses"))
	{
		Node bus_config = item.second;
		if (bus_config.IsMap() && bus_config["board_layout_file"])
		{
			bus_config["board_layout_file"] = resolve(path.parent_path(), text(bus_config["board_layout_file"], "board_layout_file")).string();
		}
	}
	if (!doc["extends"])
	{
		return doc;
	}
	const fs::path parent = resolve(path.parent_path(), text(doc["extends"], "extends"));
	doc.remove("extends");
	return merge(document(parent, seen), doc);
}

RawBusSpec busSpec(const Node & bus_config, const std::string & name)
{
	keys(
		bus_config, name,
		{"backend", "endpoint", "connection", "protocol", "statemachine", "rate_hz", "wait_ready_s", "timing_mode", "command_timeout_s", "baudrate", "stale_cycles", "feedback_timeout_s",
		"board_ctrl_words", "board_layout_file", "export_bus_state", "scheduling", "execution_mode", "io_budget_us", "max_rx_frames_per_cycle"});
	RawBusSpec raw;
	auto & bus_parameters = raw.bus_params;
	raw.bus = bus_parameters["bus"] = choice(bus_config["backend"], "backend", {"canfd", "serial", "udp"});
	require(bool(bus_config["endpoint"]) != bool(bus_config["connection"]), name + ": specify endpoint XOR connection");
	if (raw.bus != "udp")
	{
		for (const auto field : {"connection", "feedback_timeout_s", "board_ctrl_words", "board_layout_file"})
		{
			require(!bus_config[field], name + ": UDP only: " + field);
		}
	}
	if (bus_config["endpoint"])
	{
		raw.endpoint = text(bus_config["endpoint"], "endpoint");
	}
	else
	{
		const Node connection = bus_config["connection"];
		keys(connection, "connection", {"peer_ip", "peer_port", "bind_port"});
		const std::string ip = text(connection["peer_ip"], "peer_ip");
		in_addr addr{};
		require(inet_pton(AF_INET, ip.c_str(), &addr) == 1, "invalid peer_ip");
		const std::string peer = integer(connection["peer_port"], "peer_port", 1, 65535);
		raw.endpoint = ip + ":" + peer + ":" + (connection["bind_port"] ? integer(connection["bind_port"], "bind_port", 1, 65535) : peer);
	}
	bus_parameters["endpoint"] = raw.endpoint;
	if (bus_config["protocol"])
	{
		raw.protocol = bus_parameters["protocol"] = text(bus_config["protocol"], "protocol");
	}
	if (bus_config["statemachine"])
	{
		raw.statemachine = bus_parameters["statemachine"] = text(bus_config["statemachine"], "statemachine");
	}
	raw.rate_hz = bus_config["rate_hz"] ? number(bus_config["rate_hz"], "rate_hz") : 500;
	require(raw.rate_hz > 0, "rate_hz must be positive");
	bus_parameters["rate_hz"] = decimal(raw.rate_hz);
	bus_parameters["wait_ready_s"] = bus_config["wait_ready_s"] ? decimal(number(bus_config["wait_ready_s"], "wait_ready_s", 0)) : "3";
	bus_parameters["export_bus_state"] = boolean(bus_config, "export_bus_state", false) ? "true" : "false";
	bus_parameters["allow_legacy_motion_params"] = "true";
	if (bus_config["baudrate"])
	{
		bus_parameters["baudrate"] = integer(bus_config["baudrate"], "baudrate", 1, INT32_MAX);
	}
	if (bus_config["command_timeout_s"])
	{
		bus_parameters["command_timeout_s"] = positive(bus_config["command_timeout_s"], "command_timeout_s");
	}
	if (bus_config["timing_mode"])
	{
		bus_parameters["timing_mode"] = choice(bus_config["timing_mode"], "timing_mode", {"detached", "time_grid", "phase_lock", "hardware_paced"});
	}
	if (bus_config["stale_cycles"])
	{
		bus_parameters["stale_cycles"] = integer(bus_config["stale_cycles"], "stale_cycles", 1, INT64_MAX);
	}
	if (bus_config["feedback_timeout_s"])
	{
		bus_parameters["board_feedback_timeout_s"] = positive(bus_config["feedback_timeout_s"], "feedback_timeout_s");
	}
	if (bus_config["board_layout_file"])
	{
		bus_parameters["board_layout_file"] = text(bus_config["board_layout_file"], "board_layout_file");
	}
	if (bus_config["board_ctrl_words"])
	{
		const Node words = bus_config["board_ctrl_words"];
		require(words.IsSequence() && words.size() == 4, "board_ctrl_words: expected four bytes");
		std::ostringstream out;
		for (size_t i = 0; i < 4; ++i)
		{
			out << (i ? ",0x" : "0x") << std::hex << std::setfill('0') << std::setw(2) << std::stoi(integer(words[i], "board_ctrl_words", 0, 255));
		}
		bus_parameters["board_ctrl_words"] = out.str();
	}
	const Node scheduling = bus_config["scheduling"] && bus_config["scheduling"].IsNull() ? Node(YAML::NodeType::Map) : section(bus_config, "scheduling");
	keys(scheduling, "scheduling", {"thread_priority", "cpu_affinity"});
	const std::string execution = bus_config["execution_mode"] ? choice(bus_config["execution_mode"], "execution_mode", {"threaded", "external_driven"}) : "threaded";
	if (bus_config["execution_mode"])
	{
		bus_parameters["execution_mode"] = execution;
	}
	if (execution == "external_driven")
	{
		require(raw.bus != "serial", "serial does not support external_driven");
		require(scheduling.size() == 0, "external_driven excludes scheduling");
		require(!bus_config["timing_mode"] || bus_parameters.at("timing_mode") == "detached", "external_driven requires detached timing");
	}
	if (bus_config["io_budget_us"])
	{
		require(execution == "external_driven", "io_budget_us requires external_driven");
		bus_parameters["io_budget_us"] = integer(bus_config["io_budget_us"], "io_budget_us", 1, UINT64_MAX / 1000);
	}
	if (bus_config["max_rx_frames_per_cycle"])
	{
		bus_parameters["max_rx_frames_per_cycle"] = integer(bus_config["max_rx_frames_per_cycle"], "max_rx_frames_per_cycle", 1, UINT32_MAX);
	}
	for (const auto & item : scheduling)
	{
		const std::string field = item.first.Scalar();
		bus_parameters[field] = integer(item.second, field, INT32_MIN, INT32_MAX);
	}
	return raw;
}

void limits(const Node & config)
{
	keys(config, "limits", {"min", "max", "max_velocity", "max_effort", "max_step_delta", "max_kp", "max_kd", "allow_exceed_urdf"});
	boolean(config, "allow_exceed_urdf", false);
	for (const auto field : {"min", "max"})
	{
		if (config[field])
		{
			number(config[field], field);
		}
	}
	if (config["min"] && config["max"])
	{
		require(number(config["min"], "min") < number(config["max"], "max"), "min >= max");
	}
	for (const auto field : {"max_velocity", "max_step_delta"})
	{
		if (config[field])
		{
			positive(config[field], field);
		}
	}
	for (auto field : {"max_kp", "max_kd"})
	{
		if (config[field])
		{
			number(config[field], field, 0);
		}
	}
	if (config["max_effort"])
	{
		number(config["max_effort"], "max_effort", 0);
	}
}

void gain(Params & parameters, const std::string & key, const Node & value)
{
	const bool is_slot_gain = key.rfind("pcl_", 0) == 0;
	const double gain_value = number(value, key);
	require(gain_value >= 0, key + ": negative gain");
	parameters[is_slot_gain ? "slot_" + key : key] = decimal(gain_value);
}

void gains(Params & parameters, const Node & config)
{
	keys(config, "gains", {"kp", "kd", "pcl_kp", "pcl_kd"});
	for (const auto & entry : config)
	{
		gain(parameters, entry.first.Scalar(), entry.second);
	}
}

void device(Params & parameters, const Node & config)
{
	if (config["ratio"])
	{
		parameters["ratio"] = decimal(number(config["ratio"], "ratio", 0));
	}
	if (config["disabled_policy"])
	{
		parameters["disabled_policy"] = choice(config["disabled_policy"], "disabled_policy", {"hold_position", "stop"});
	}
}

void slot(Params & parameters, const Node & config)
{
	if (config["slot_kind"])
	{
		parameters["slot_kind"] = choice(config["slot_kind"], "slot_kind", {"arm_head", "wheel_drive", "steer", "lift"});
	}
}

void address(Params & parameters, const Node & config)
{
	keys(config, "address", {"id", "can_send_id", "can_recv_id", "slot_kind", "slot_bus", "slot_motor", "direction", "rx_extra_sign"});
	slot(parameters, config);
	for (const auto field : {"id", "slot_bus", "slot_motor"})
	{
		if (config[field])
		{
			parameters[std::string_view(field) == "id" ? "node_id" : field] = integer(config[field], field, 0, 255);
		}
	}
	for (const auto field : {"can_send_id", "can_recv_id"})
	{
		if (config[field])
		{
			parameters[field] = integer(config[field], field, 0, UINT32_MAX);
		}
	}
	for (const auto field : {"direction", "rx_extra_sign"})
	{
		if (config[field])
		{
			parameters[std::string("slot_") + field] = decimal(number(config[field], field));
		}
	}
}

HardwareConfigDocument compile(const Node & doc)
{
	boolean(doc, "allow_exceed_urdf", false);
	for (const auto & entry : section(doc, "xacro_args"))
	{
		require(entry.second.IsScalar(), "xacro_args: expected scalar");
	}
	const Node global = section(doc, "limits");
	for (const auto & entry : global)
	{
		limits(entry.second);
	}
	HardwareConfigDocument result;
	std::map<std::string, size_t> index;
	for (const auto & entry : section(doc, "buses"))
	{
		const std::string name = entry.first.Scalar();
		index.emplace(name, result.buses.size());
		result.buses.push_back({name, busSpec(entry.second, name)});
	}
	std::map<std::string, Params> profiles;
	for (const auto & entry : section(doc, "device_profiles"))
	{
		const std::string name = entry.first.Scalar();
		const Node device_config = entry.second;
		keys(device_config, name, {"protocol", "statemachine", "ratio", "disabled_policy", "slot_kind", "gains"});
		auto & parameters = profiles[name];
		for (const auto field : {"protocol", "statemachine"})
		{
			if (device_config[field])
			{
				parameters[field] = text(device_config[field], field);
			}
		}
		device(parameters, device_config);
		slot(parameters, device_config);
		gains(parameters, section(device_config, "gains"));
	}
	const Node sets = section(doc, "gain_sets");
	for (const auto & entry : sets)
	{
		keys(entry.second, entry.first.Scalar(), {"kp", "kd", "pcl_kp", "pcl_kd"});
		for (const auto & column : entry.second)
		{
			require(column.second.IsSequence(), "gain_sets: expected list");
			Params checked;
			for (const auto & gain_value : column.second)
			{
				gain(checked, column.first.Scalar(), gain_value);
			}
		}
	}
	std::set<std::string> names;
	for (const auto & entry : section(doc, "parts"))
	{
		const Node part = entry.second;
		const std::string label = entry.first.Scalar();
		keys(part, label, {"enabled", "bus", "profile", "gain_set", "joint_order", "joints"});
		const Node axes = section(part, "joints");
		const bool enabled = boolean(part, "enabled", true);
		const std::string bus = part["bus"] ? text(part["bus"], "bus") : "";
		require((bus.empty() && axes.size() == 0) || index.count(bus), label + ": unknown bus " + bus);
		const std::string profile = part["profile"] ? text(part["profile"], "profile") : "";
		require(profile.empty() || profiles.count(profile), label + ": unknown profile " + profile);
		std::vector<std::string> order;
		if (part["joint_order"])
		{
			require(part["joint_order"].IsSequence(), label + ": joint_order must be a list");
			for (const auto & joint : part["joint_order"])
			{
				order.push_back(text(joint, "joint_order"));
			}
			require(order.size() == axes.size(), label + ": joint_order size mismatch");
		}
		else
		{
			for (const auto & axis : axes)
			{
				order.push_back(axis.first.Scalar());
			}
		}
		Node table(YAML::NodeType::Map);
		if (part["gain_set"])
		{
			const std::string key = text(part["gain_set"], "gain_set");
			require(part["joint_order"] && sets[key], label + ": gain_set requires joint_order and known set");
			table = sets[key];
			for (const auto & column : table)
			{
				require(!column.second.size() || column.second.size() == order.size(), label + ": gain_set length mismatch");
			}
		}
		for (size_t i = 0; i < order.size(); ++i)
		{
			const auto & name = order[i];
			require(axes[name] && names.insert(name).second, label + ": duplicate or unknown joint " + name);
			const Node axis = axes[name];
			keys(axis, name, {"profile", "motion", "disabled_policy", "ratio", "address", "gains", "limits"});
			const std::string key = axis["profile"] ? text(axis["profile"], "profile") : profile;
			require(key.empty() || profiles.count(key), name + ": unknown profile " + key);
			RawJointSpec joint{name, {}};
			auto & parameters = joint.params;
			if (!key.empty())
			{
				parameters = profiles.at(key);
			}
			const bool motion = boolean(axis, "motion", enabled);
			require(enabled || !motion, name + ": motion=true in disabled part");
			parameters["motion"] = motion ? "true" : "false";
			device(parameters, axis);
			address(parameters, section(axis, "address"));
			for (const auto & column : table)
			{
				if (column.second.size())
				{
					gain(parameters, column.first.Scalar(), column.second[i]);
				}
			}
			gains(parameters, section(axis, "gains"));
			const Node local = section(axis, "limits");
			limits(local);
			const auto effective = global[name] ? merge(local, global[name]) : local;
			limits(effective);
			for (const std::string gain_name : {"kp", "kd"})
			{
				const auto bound = "max_" + gain_name;
				if (!effective[bound])
				{
					continue;
				}
				const double cap = number(effective[bound], bound, 0);
				parameters[bound] = decimal(cap);
				for (const auto & field : {gain_name, "slot_pcl_" + gain_name})
				{
					require(!parameters.count(field) || std::stod(parameters.at(field)) <= cap, name + ": gain exceeds " + bound);
				}
			}
			if (effective["max_velocity"])
			{
				parameters["max_velocity"] = positive(effective["max_velocity"], "max_velocity");
			}
			result.buses[index.at(bus)].raw.joints.push_back(std::move(joint));
		}
	}
	auto & entries = result.buses;
	entries.erase(
		std::remove_if(
			entries.begin(), entries.end(),
			[](const auto & entry)
			{
				return entry.raw.joints.empty() && !entry.raw.bus_params.count("board_layout_file");
			}),
		entries.end());
	require(!entries.empty(), "no connected buses or board inventory");
	return result;
}
} // namespace

bool loadHardwareConfigFile(const std::string & path, HardwareConfigDocument & out, std::string & error)
{
	try
	{
		std::set<fs::path> seen;
		out = compile(document(resolve(fs::current_path(), path), seen));
		error.clear();
		return true;
	}
	catch (const std::exception & e)
	{
		error = path + ": " + e.what();
		return false;
	}
}
} // namespace unistackbot_bus
