#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_canfd/canfd_master.hpp"
#include "unistackbot_protocol/protocol_factory.hpp"
#include "unistackbot_serial/serial_master.hpp"
#include "unistackbot_statemachine/node_safety_factory.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"
#include "unistackbot_udp_board/udp_master.hpp"

#include <algorithm>
#include <cstdio>
#include <memory>
#include <string>

namespace
{

class TestPeripheral final : public unistackbot_protocol::ProtocolCore
{
public:
	explicit TestPeripheral(unistackbot_protocol::ProtocolKind kind) : kind_(kind)
	{
	}
	[[nodiscard]] unistackbot_protocol::ProtocolKind kind() const override
	{
		return kind_;
	}
	[[nodiscard]] bool isRatioValid(double) const override
	{
		return true;
	}
	[[nodiscard]] bool isNodeIdValid(std::uint8_t) const override
	{
		return true;
	}
	[[nodiscard]] unistackbot_protocol::FrameSpec frameSpec() const override
	{
		return {};
	}
	[[nodiscard]] std::size_t encode(std::uint8_t *, std::size_t, const unistackbot_protocol::NodeCommand &, std::uint8_t, double) const override
	{
		return 0;
	}
	[[nodiscard]] bool decode(const std::uint8_t *, std::size_t, unistackbot_protocol::NodeFeedback &, double) const override
	{
		return false;
	}

private:
	unistackbot_protocol::ProtocolKind kind_;
};

class TestSafety final : public unistackbot_statemachine::NodeSafety
{
public:
	void update(const unistackbot_protocol::NodeFeedback & feedback) override
	{
		last_feedback_ = feedback;
		state_ = unistackbot_statemachine::NeutralState::kReady;
	}

	[[nodiscard]] unistackbot_protocol::NodeCommand enableCommand() const override
	{
		return {};
	}

	[[nodiscard]] unistackbot_protocol::NodeCommand disableCommand() const override
	{
		return {};
	}
};

} // namespace

int main()
{
	using namespace unistackbot_bus;
	static_assert(static_cast<std::uint8_t>(unistackbot_protocol::ProtocolKind::kGpio) == 2);

	using namespace unistackbot_protocol;
	using namespace unistackbot_statemachine;
	const auto gpio_maker = []() -> std::unique_ptr<ProtocolCore>
	{
		return std::make_unique<TestPeripheral>(ProtocolKind::kGpio);
	};
	const auto sensor_maker = []() -> std::unique_ptr<ProtocolCore>
	{
		return std::make_unique<TestPeripheral>(ProtocolKind::kSensor);
	};
	const auto safety_maker = []() -> std::unique_ptr<NodeSafety>
	{
		return std::make_unique<TestSafety>();
	};
	if (registerProtocolCore("", gpio_maker) || registerProtocolCore("invalid", nullptr) || registerProtocolCore("dm4310", gpio_maker) || registerNodeSafety("", safety_maker) ||
		registerNodeSafety("invalid", nullptr) || registerNodeSafety("unitree_im", safety_maker))
	{
		return 8;
	}
	if (!registerProtocolCore("test_gpio", gpio_maker) || !registerProtocolCore("test_sensor", sensor_maker) || !registerNodeSafety("test_safety", safety_maker) ||
		registerProtocolCore("test_gpio", sensor_maker) || registerNodeSafety("test_safety", safety_maker))
	{
		return 9;
	}
	const auto gpio_protocol = createProtocolCore("test_gpio");
	const auto sensor_protocol = createProtocolCore("test_sensor");
	const auto builtin_protocol = createProtocolCore("dm4310");
	const auto safety = createNodeSafety("test_safety");
	const auto builtin_safety = createNodeSafety("unitree_im");
	const auto protocols = availableProtocolCores();
	const auto machines = availableNodeSafetyMachines();
	if (!gpio_protocol || gpio_protocol->kind() != ProtocolKind::kGpio || !sensor_protocol || sensor_protocol->kind() != ProtocolKind::kSensor || !builtin_protocol ||
		builtin_protocol->kind() != ProtocolKind::kActuator || !dynamic_cast<TestSafety *>(safety.get()) || !builtin_safety || dynamic_cast<TestSafety *>(builtin_safety.get()) ||
		std::find(protocols.begin(), protocols.end(), "test_gpio") == protocols.end() || std::find(machines.begin(), machines.end(), "test_safety") == machines.end())
	{
		return 10;
	}
	std::puts("PASS startup factory registration, listing, rejection and preservation of built-in keys");

	RawBusSpec raw;
	raw.gpios.push_back({"valve", {"open"}, {"ready"}, {{"id", "7"}}});
	ResolvedBusTopology resolved;
	std::string error;
	if (!defaultConfigureBus(raw, resolved, error) || resolved.config.gpios.size() != 1)
	{
		return 1;
	}
	const auto & gpio = resolved.config.gpios.front();
	if (gpio.name != "valve" || gpio.command_interfaces != raw.gpios.front().command_interfaces || gpio.state_interfaces != raw.gpios.front().state_interfaces ||
		gpio.params != raw.gpios.front().params)
	{
		return 2;
	}

	unistackbot_canfd::CanFdMaster can;
	unistackbot_serial::SerialMaster serial;
	MasterBase & master = serial;
	master.publishGpio({{{1.0}}});
	std::vector<GpioSnapshot> out{{{3.0}, true, 4, 5}};
	if (master.takeGpio(out) || out.size() != 1 || out.front().values != std::vector<double>{3.0} || !out.front().valid || out.front().stamp_ns != 4 || out.front().sequence != 5)
	{
		return 3;
	}
	MasterConfig config;
	config.endpoint = "unused";
	config.rate_hz = 100;
	config.nodes.resize(1);
	config.nodes.front().ratio = 1;
	config.nodes.front().can_send_id = 1;
	config.nodes.front().can_recv_id = 2;
	for (const char * kind : {"test_gpio", "test_sensor"})
	{
		config.protocol = kind;
		if (can.start(config) || serial.start(config))
		{
			return 4;
		}
	}
	raw.bus = "udp";
	raw.endpoint = "127.0.0.1:29836:29837";
	raw.rate_hz = 500;
	raw.joints.push_back({"arm", {{"slot_kind", "arm_head"}, {"slot_bus", "0"}, {"slot_motor", "0"}}});
	if (!unistackbot_udp_board::configureUdpBoard(raw, resolved, error) || resolved.config.gpios.size() != 1)
	{
		return 5;
	}
	const auto & udp_gpio = resolved.config.gpios.front();
	if (udp_gpio.name != raw.gpios.front().name || udp_gpio.command_interfaces != raw.gpios.front().command_interfaces || udp_gpio.state_interfaces != raw.gpios.front().state_interfaces ||
		udp_gpio.params != raw.gpios.front().params)
	{
		return 6;
	}
	unistackbot_udp_board::UdpMaster udp;
	config.gpios = raw.gpios;
	if (can.start(config) || serial.start(config) || udp.start(resolved.config) || can.running() || serial.running())
	{
		return 7;
	}
	std::puts("PASS CAN, Serial and UDP reject GPIO configuration; UDP assembly preserves GPIO resources");
	std::puts("PASS CAN and Serial reject peripheral codecs; topology and default GPIO calls preserve caller state");
	return 0;
}
