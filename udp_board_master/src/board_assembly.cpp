#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <map>
#include <string_view>
#include <type_traits>

#include <yaml-cpp/yaml.h>
namespace unistackbot_udp_board
{
namespace
{

template <typename T> [[nodiscard]] bool parseNumber(std::string_view text, T & result)
{
	const auto value = std::from_chars(text.data(), text.data() + text.size(), result);
	if (value.ec != std::errc{} || value.ptr != text.data() + text.size())
	{
		return false;
	}
	if constexpr (std::is_floating_point_v<T>)
	{
		return std::isfinite(result);
	}
	return true;
}

[[nodiscard]] bool parseWord(std::string_view text, std::uint8_t & word)
{
	const auto first = text.find_first_not_of(" \t");
	if (first == std::string_view::npos)
	{
		return false;
	}
	const auto last = text.find_last_not_of(" \t");
	text = text.substr(first, last - first + 1);
	int base = 10;
	if (text.substr(0, 2) == "0x" || text.substr(0, 2) == "0X")
	{
		text.remove_prefix(2);
		base = 16;
	}
	unsigned value{};
	const auto parsed = std::from_chars(text.data(), text.data() + text.size(), value, base);
	if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() || value > UINT8_MAX)
	{
		return false;
	}
	word = static_cast<std::uint8_t>(value);
	return true;
}
} // namespace

bool parseJointSlot(const std::unordered_map<std::string, std::string> & params, JointSlot & joint_slot, std::string & error)
{
	using unistackbot_protocol::SlotKind;
	JointSlot parsed;
	parsed.slot.kind = SlotKind::kUnused;
	parsed.statemachine = "udp_board";
	const auto kind = params.find("slot_kind");
	if (kind != params.end())
	{
		if (kind->second == "arm_head")
		{
			parsed.slot.kind = SlotKind::kArmHead;
		}
		else if (kind->second == "wheel_drive")
		{
			parsed.slot.kind = SlotKind::kWheelDrive;
		}
		else if (kind->second == "steer")
		{
			parsed.slot.kind = SlotKind::kSteer;
		}
		else if (kind->second == "lift")
		{
			parsed.slot.kind = SlotKind::kLift;
		}
		else
		{
			error = "invalid slot_kind: " + kind->second;
			return false;
		}
	}
	if (parsed.slot.kind != SlotKind::kArmHead && parsed.slot.kind != SlotKind::kUnused)
	{
		parsed.statemachine = "udp_board_chassis";
	}
	const auto read = [&](const char * key, auto & result)
	{
		const auto entry = params.find(key);
		if (entry != params.end() && !parseNumber(entry->second, result))
		{
			error = std::string("invalid ") + key + ": " + entry->second;
			return false;
		}
		return true;
	};
	if (!read("slot_bus", parsed.slot.bus) || !read("slot_motor", parsed.slot.motor) || !read("slot_direction", parsed.slot.direction) || !read("slot_rx_extra_sign", parsed.slot.rx_extra_sign) ||
		!read("slot_pcl_kp", parsed.slot.pcl_kp) || !read("slot_pcl_kd", parsed.slot.pcl_kd))
	{
		return false;
	}
	parsed.motion = params.count("motion") != 0 && params.at("motion") == "true";
	joint_slot = std::move(parsed);
	return true;
}

bool parseBoardParams(const std::unordered_map<std::string, std::string> & params, BoardAssembly & board_assembly, std::string & error)
{
	BoardAssembly parsed;
	const auto words = params.find("board_ctrl_words");
	if (words != params.end())
	{
		std::string_view words_text = words->second;
		for (std::size_t bus_index = 0; bus_index < std::size(parsed.ctrl_words); ++bus_index)
		{
			const auto comma = words_text.find(',');
			if (!parseWord(words_text.substr(0, comma), parsed.ctrl_words[bus_index]) || ((bus_index + 1 == std::size(parsed.ctrl_words)) != (comma == std::string_view::npos)))
			{
				error = "invalid board_ctrl_words: expected four decimal or hexadecimal bytes";
				return false;
			}
			if (comma != std::string_view::npos)
			{
				words_text.remove_prefix(comma + 1);
			}
		}
	}
	const auto timeout = params.find("board_feedback_timeout_s");
	if (timeout != params.end() && (!parseNumber(timeout->second, parsed.feedback_timeout_s) || parsed.feedback_timeout_s <= 0 || parsed.feedback_timeout_s >= static_cast<double>(UINT64_MAX) / 1e9))
	{
		error = "invalid board_feedback_timeout_s: " + timeout->second;
		return false;
	}
	board_assembly = std::move(parsed);
	return true;
}

bool assembleBoard(const std::vector<JointSlot> & joints, unistackbot_protocol::BoardLayout & layout, std::string & error)
{
	layout.slots.clear();
	for (const auto & joint_slot : joints)
	{
		layout.slots.push_back(joint_slot.slot);
	}
	std::string detail;
	if (!unistackbot_protocol::validateBoardLayout(layout, &detail))
	{
		error = detail;
		return false;
	}
	return true;
}
// ── D3-B: 物理整板槽位库存 (board_layout_file) ──
// 逻辑装配 (deploy/2 parts) 裁剪公开关节不改变物理帧: 库存 = 全部已安装电机
// (不伪装 kUnused), URDF joint = 逻辑导出子集。双源对账: URDF 关节声明了 slot param
// 时与库存逐字段比较, 不一致拒启 (装配资产漂移防线)。
namespace
{
struct PhysNode
{
	std::string name;
	unistackbot_udp_board::JointSlot slot;
};

[[nodiscard]] bool loadBoardLayoutFile(const std::string & path, std::vector<PhysNode> & nodes, std::string & error)
{
	YAML::Node doc;
	try
	{
		doc = YAML::LoadFile(path);
	}
	catch (const YAML::Exception & e)
	{
		error = "板库存 yaml 读取失败: " + std::string(e.what());
		return false;
	}
	if (!doc["joints"] || !doc["joints"].IsSequence())
	{
		error = "板库存缺 joints 序列: " + path;
		return false;
	}
	std::map<std::string, bool> seen;
	for (const auto & joint_entry : doc["joints"])
	{
		PhysNode physical_node;
		if (!joint_entry["name"] || !joint_entry["kind"] || !joint_entry["bus"] || !joint_entry["motor"])
		{
			error = "板库存条目缺 name/kind/bus/motor: " + path;
			return false;
		}
		physical_node.name = joint_entry["name"].as<std::string>();
		if (seen.count(physical_node.name) != 0)
		{
			error = "板库存关节重名: " + physical_node.name;
			return false;
		}
		seen[physical_node.name] = true;
		// 槽位字段复用 parseJointSlot 的词表与缺省 (kind 字符串 → SlotKind/状态机选择)
		std::unordered_map<std::string, std::string> slot_parameters;
		slot_parameters["slot_kind"] = joint_entry["kind"].as<std::string>();
		slot_parameters["slot_bus"] = joint_entry["bus"].as<std::string>();
		slot_parameters["slot_motor"] = joint_entry["motor"].as<std::string>();
		if (joint_entry["direction"])
		{
			slot_parameters["slot_direction"] = joint_entry["direction"].as<std::string>();
		}
		if (joint_entry["rx_extra_sign"])
		{
			slot_parameters["slot_rx_extra_sign"] = joint_entry["rx_extra_sign"].as<std::string>();
		}
		if (joint_entry["pcl_kp"])
		{
			slot_parameters["slot_pcl_kp"] = joint_entry["pcl_kp"].as<std::string>();
		}
		if (joint_entry["pcl_kd"])
		{
			slot_parameters["slot_pcl_kd"] = joint_entry["pcl_kd"].as<std::string>();
		}
		if (!parseJointSlot(slot_parameters, physical_node.slot, error))
		{
			return false;
		}
		if (physical_node.slot.slot.kind == unistackbot_protocol::SlotKind::kUnused)
		{
			error = "板库存条目 kind 不在词表 (arm_head|wheel_drive|steer|lift): " + physical_node.name;
			return false;
		}
		nodes.push_back(std::move(physical_node));
	}
	if (nodes.empty())
	{
		error = "板库存为空: " + path;
		return false;
	}
	return true;
}

// 双源槽位对账: URDF slot param 与库存逐字段相等 (未声明字段跳过——库存为单一来源)
[[nodiscard]] bool slotParamsMatch(const std::unordered_map<std::string, std::string> & urdf, const unistackbot_protocol::SlotConv & slot, std::string & detail)
{
	// 每次调用现算 (static 会固化首次传入的 slot 值——实测所有关节都跟第一个关节比, 装配对账全错)
	const struct
	{
		const char * key;
		double value;
	} fields[] = {
		{"slot_bus", static_cast<double>(slot.bus)},
		{"slot_motor", static_cast<double>(slot.motor)},
		{"slot_direction", slot.direction},
		{"slot_rx_extra_sign", slot.rx_extra_sign},
		{"slot_pcl_kp", slot.pcl_kp},
		{"slot_pcl_kd", slot.pcl_kd},
	};
	for (const auto & field : fields)
	{
		const auto it = urdf.find(field.key);
		if (it == urdf.end())
		{
			continue;
		}
		double value{};
		std::uint8_t address{};
		bool accepted = false;
		if (it->first == "slot_bus" || it->first == "slot_motor")
		{
			accepted = parseNumber(it->second, address);
			value = address;
		}
		else
		{
			accepted = parseNumber(it->second, value);
		}
		if (!accepted || value != field.value)
		{
			detail = std::string(field.key) + "=" + it->second + " vs 库存 " + std::to_string(field.value);
			return false;
		}
	}
	const auto kind = urdf.find("slot_kind");
	if (kind != urdf.end())
	{
		std::unordered_map<std::string, std::string> kind_parameters{{"slot_kind", kind->second}};
		JointSlot parsed;
		if (!parseJointSlot(kind_parameters, parsed, detail))
		{
			return false;
		}
		if (parsed.slot.kind != slot.kind)
		{
			detail = std::string("slot_kind=") + kind->second + " vs 库存 kind 不一致";
			return false;
		}
	}
	return true;
}
} // namespace

const UdpBoardConfig * findUdpBoardConfig(const unistackbot_bus::MasterConfig & config) noexcept
{
	return dynamic_cast<const UdpBoardConfig *>(config.backend_config.get());
}

bool configureUdpBoard(const unistackbot_bus::RawBusSpec & raw, unistackbot_bus::ResolvedBusTopology & out, std::string & error)
{
	using namespace unistackbot_bus;
	ResolvedBusTopology result;
	auto & cfg = result.config;
	cfg.endpoint = raw.endpoint;
	cfg.rate_hz = raw.rate_hz;
	cfg.protocol = raw.protocol;
	cfg.statemachine = raw.statemachine;
	cfg.bus_params = raw.bus_params;
	if (!configureTiming(cfg, error))
	{
		return false;
	}
	cfg.sensors = raw.sensors;
	cfg.gpios = raw.gpios;
	BoardAssembly board;
	if (!parseBoardParams(raw.bus_params, board, error))
	{
		return false;
	}
	auto board_config = std::make_shared<UdpBoardConfig>();
	std::copy_n(board.ctrl_words, 4, board_config->ctrl_words);
	board_config->feedback_timeout_s = board.feedback_timeout_s;
	cfg.feedback_timeout_s = board_config->feedback_timeout_s;

	std::vector<PhysNode> inventory;
	const auto file = raw.bus_params.find("board_layout_file");
	if (file != raw.bus_params.end() && !file->second.empty())
	{
		try
		{
			if (!loadBoardLayoutFile(file->second, inventory, error))
			{
				return false;
			}
		}
		catch (const YAML::Exception & e)
		{
			error = e.what();
			return false;
		}
	}
	else
	{
		for (const auto & joint_entry : raw.joints)
		{
			JointSlot parsed;
			if (!parseJointSlot(joint_entry.params, parsed, error))
			{
				error = joint_entry.name + ": " + error;
				return false;
			}
			inventory.push_back({joint_entry.name, parsed});
		}
	}
	std::map<std::string, std::size_t> indices;
	for (const auto & physical : inventory)
	{
		const auto & slot = physical.slot.slot;
		if (physical.name.empty() || !indices.emplace(physical.name, cfg.nodes.size()).second || cfg.nodes.size() > UINT8_MAX)
		{
			error = "invalid physical node or slot_kind: " + physical.name;
			return false;
		}
		NodeSpec node;
		node.name = physical.name;
		node.id = static_cast<std::uint8_t>(cfg.nodes.size());
		node.statemachine = physical.slot.statemachine;
		node.default_kp = slot.pcl_kp;
		node.default_kd = slot.pcl_kd;
		cfg.nodes.push_back(std::move(node));
		board_config->layout.slots.push_back(slot);
		result.physical_names.push_back(physical.name);
		result.disabled_policy.push_back(slot.kind == unistackbot_protocol::SlotKind::kArmHead ? DisabledHoldPolicy::kHoldPosition : DisabledHoldPolicy::kStop);
	}
	if (!unistackbot_protocol::validateBoardLayout(board_config->layout, &error))
	{
		return false;
	}
	for (const auto & joint : raw.joints)
	{
		const auto it = indices.find(joint.name);
		if (it == indices.end())
		{
			error = "missing or duplicate logical joint: " + joint.name;
			return false;
		}
		const auto physical_index = it->second;
		if (!slotParamsMatch(joint.params, board_config->layout.slots[physical_index], error) || !parseNodeGains(joint, cfg.nodes[physical_index], error) ||
			!parseDisabledPolicy(joint, result.disabled_policy[physical_index], error))
		{
			return false;
		}
		cfg.nodes[physical_index].params = joint.params;
		result.logical_to_physical.push_back(physical_index);
		indices.erase(it);
	}
	cfg.backend_config = std::move(board_config);
	out = std::move(result);
	return true;
}
} // namespace unistackbot_udp_board
