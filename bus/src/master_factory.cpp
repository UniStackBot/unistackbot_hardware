#include "unistackbot_bus/master_factory.hpp"

#include <charconv>
#include <cmath>
#include <map>
#include <string_view>
#include <type_traits>
#include <unordered_set>

namespace unistackbot_bus
{
namespace
{

using Maker = std::unique_ptr<MasterBase> (*)();

// 可变注册表 —— 函数局部 static 规避初始化顺序问题。
// 注册经 registerMaster() 由各实现包的 registerToMasterFactory() 在组合根启动期调用
// (单线程上下文不加锁, 运行期注册属违规)。内置条目: 无 (全部来自实现包)。
std::map<std::string, Maker> & registry()
{
	static std::map<std::string, Maker> reg;
	return reg;
}

} // namespace

bool registerMaster(const std::string & name, std::unique_ptr<MasterBase> (*maker)())
{
	if (maker == nullptr || registry().find(name) != registry().end())
	{
		return false;
	}
	registry()[name] = maker;
	return true;
}

namespace
{
auto & configurators()
{
	static std::map<std::string, BusConfigurator> table;
	return table;
}

// Reject overflow and trailing junk before narrowing to the wire type.
template <typename T> bool number(const std::unordered_map<std::string, std::string> & params, const char * key, T & value, std::string & error)
{
	const auto it = params.find(key);
	if (it == params.end())
	{
		return true;
	}
	std::string_view text(it->second);
	const auto end = text.data() + text.size();
	std::from_chars_result result;
	if constexpr (std::is_integral_v<T>)
	{
		const bool hex = text.substr(0, 2) == "0x" || text.substr(0, 2) == "0X";
		if (hex)
		{
			text.remove_prefix(2);
		}
		result = std::from_chars(text.data(), end, value, hex ? 16 : 10);
	}
	else
	{
		result = std::from_chars(text.data(), end, value);
	}
	if (result.ec == std::errc{} && result.ptr == end && std::isfinite(value))
	{
		return true;
	}
	error = std::string("invalid ") + key + "=" + it->second;
	return false;
}
} // namespace

bool parseNodeGains(const RawJointSpec & joint, NodeSpec & node, std::string & error)
{
	const auto & parameters = joint.params;
	double slot_kp = node.default_kp;
	double slot_kd = node.default_kd;
	if (!number(parameters, "slot_pcl_kp", slot_kp, error) || !number(parameters, "slot_pcl_kd", slot_kd, error) || !number(parameters, "max_kp", node.max_kp, error) ||
		!number(parameters, "max_kd", node.max_kd, error))
	{
		return false;
	}
	node.default_kp = slot_kp;
	node.default_kd = slot_kd;
	if (!number(parameters, "kp", node.default_kp, error) || !number(parameters, "kd", node.default_kd, error))
	{
		return false;
	}
	const auto flag = parameters.find("dynamic_gains");
	if ((flag != parameters.end() && flag->second != "true" && flag->second != "false") || (parameters.count("max_kp") && node.max_kp < 0) || (parameters.count("max_kd") && node.max_kd < 0) ||
		!node.validGains() || !node.acceptsGains(slot_kp, slot_kd))
	{
		error = "invalid gain or gain limit: " + joint.name;
		return false;
	}
	node.dynamic_gains = flag != parameters.end() && flag->second == "true";
	return true;
}

bool registerBusConfigurator(const std::string & name, BusConfigurator frame_length)
{
	return frame_length && !name.empty() && configurators().emplace(name, frame_length).second;
}

BusConfigurator findBusConfigurator(const std::string & name)
{
	const auto it = configurators().find(name);
	return it == configurators().end() ? nullptr : it->second;
}

bool parseDisabledPolicy(const RawJointSpec & joint, DisabledHoldPolicy & policy, std::string & error)
{
	const auto it = joint.params.find("disabled_policy");
	if (it == joint.params.end())
	{
		return true;
	}
	if (it->second == "hold_position")
	{
		policy = DisabledHoldPolicy::kHoldPosition;
	}
	else if (it->second == "stop")
	{
		policy = DisabledHoldPolicy::kStop;
	}
	else
	{
		error = joint.name + ": invalid disabled_policy=" + it->second;
		return false;
	}
	return true;
}

bool configureTiming(MasterConfig & cfg, std::string & error)
{
	if (!number(cfg.bus_params, "command_timeout_s", cfg.command_timeout_s, error))
	{
		return false;
	}
	const auto execution = cfg.bus_params.find("execution_mode");
	if (execution != cfg.bus_params.end())
	{
		if (execution->second == "external_driven")
		{
			cfg.execution_mode = MasterExecutionMode::kExternalDriven;
		}
		else if (execution->second != "threaded")
		{
			error = "invalid execution_mode=" + execution->second;
			return false;
		}
	}
	std::uint64_t budget_us = 0;
	if (!number(cfg.bus_params, "io_budget_us", budget_us, error) || !number(cfg.bus_params, "max_rx_frames_per_cycle", cfg.max_rx_frames_per_cycle, error))
	{
		return false;
	}
	if (cfg.bus_params.count("io_budget_us") && (budget_us == 0 || budget_us > UINT64_MAX / 1000 || cfg.execution_mode != MasterExecutionMode::kExternalDriven))
	{
		error = "io_budget_us must be positive and requires external_driven";
		return false;
	}
	if (cfg.bus_params.count("max_rx_frames_per_cycle") && cfg.max_rx_frames_per_cycle == 0)
	{
		error = "max_rx_frames_per_cycle must be positive";
		return false;
	}
	cfg.io_budget_ns = budget_us * 1000;
	if (cfg.execution_mode == MasterExecutionMode::kExternalDriven && (cfg.bus_params.count("cpu_affinity") || cfg.bus_params.count("thread_priority")))
	{
		error = "external_driven excludes bus thread scheduling";
		return false;
	}
	const auto it = cfg.bus_params.find("timing_mode");
	if (it == cfg.bus_params.end())
	{
		return true;
	}
	const auto & mode = it->second;
	if (cfg.execution_mode == MasterExecutionMode::kExternalDriven && mode != "detached")
	{
		error = "external_driven requires detached timing";
		return false;
	}
	if (mode == "detached")
	{
		cfg.timing_mode = TimingMode::kDetached;
	}
	else if (mode == "time_grid")
	{
		cfg.timing_mode = TimingMode::kTimeGrid;
	}
	else if (mode == "phase_lock")
	{
		cfg.timing_mode = TimingMode::kPhaseLock;
	}
	else if (mode == "hardware_paced")
	{
		cfg.timing_mode = TimingMode::kHardwarePaced;
	}
	else
	{
		error = "invalid timing_mode=" + mode;
		return false;
	}
	return true;
}

bool defaultConfigureBus(const RawBusSpec & raw, ResolvedBusTopology & out, std::string & error)
{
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
	if (!number(raw.bus_params, "baudrate", cfg.baudrate, error) || !number(raw.bus_params, "thread_priority", cfg.thread_priority, error) ||
		!number(raw.bus_params, "cpu_affinity", cfg.cpu_affinity, error) || !number(raw.bus_params, "stale_cycles", cfg.stale_cycles, error))
	{
		return false;
	}

	std::unordered_set<std::string> names;
	for (const auto & joint : raw.joints)
	{
		NodeSpec node;
		node.name = joint.name;
		node.params = joint.params;
		if (!parseNodeGains(joint, node, error))
		{
			return false;
		}
		if (node.name.empty() || !names.insert(node.name).second || (cfg.nodes.size() > UINT8_MAX && !node.params.count("node_id")))
		{
			error = "invalid name or missing node_id: " + node.name;
			return false;
		}
		node.id = static_cast<std::uint8_t>(cfg.nodes.size());
		if (node.params.count("protocol"))
		{
			node.protocol = node.params.at("protocol");
		}
		if (node.params.count("statemachine"))
		{
			node.statemachine = node.params.at("statemachine");
		}
		auto policy = DisabledHoldPolicy::kStop;
		if (!number(node.params, "node_id", node.id, error) || !number(node.params, "ratio", node.ratio, error) || !number(node.params, "can_send_id", node.can_send_id, error) ||
			!number(node.params, "can_recv_id", node.can_recv_id, error) || !parseDisabledPolicy(joint, policy, error))
		{
			return false;
		}
		result.logical_to_physical.push_back(cfg.nodes.size());
		result.physical_names.push_back(node.name);
		result.disabled_policy.push_back(policy);
		cfg.nodes.push_back(std::move(node));
	}
	out = std::move(result);
	return true;
}

std::unique_ptr<MasterBase> createMaster(const std::string & name)
{
	const auto & reg = registry();
	const auto it = reg.find(name);
	if (it == reg.end())
	{
		return nullptr;
	}
	return it->second();
}

std::vector<std::string> availableMasters()
{
	std::vector<std::string> names;
	for (const auto & kv : registry())
	{
		names.push_back(kv.first);
	}
	return names;
}

} // namespace unistackbot_bus
