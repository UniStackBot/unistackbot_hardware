#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_canfd/canfd_master.hpp"
#include "unistackbot_protocol/protocol_factory.hpp"
#include "unistackbot_serial/serial_master.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"
#include "unistackbot_udp_board/udp_master.hpp"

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

unsigned int kinds_inspected = 0;

} // namespace

// Replace the protocol factory only in this test executable.
namespace unistackbot_protocol
{

std::unique_ptr<ProtocolCore> createProtocolCore(const std::string & name)
{
	++kinds_inspected;
	auto kind = ProtocolKind::kSensor;
	if (name == "test_gpio")
	{
		kind = ProtocolKind::kGpio;
	}
	return std::make_unique<TestPeripheral>(kind);
}

std::vector<std::string> availableProtocolCores()
{
	return {"test_gpio", "test_sensor"};
}

} // namespace unistackbot_protocol

int main()
{
	using namespace unistackbot_bus;
	static_assert(static_cast<std::uint8_t>(unistackbot_protocol::ProtocolKind::kGpio) == 2);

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
		const auto before = kinds_inspected;
		if (can.start(config) || serial.start(config) || kinds_inspected != before + 2)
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
