#include "ulog/ulog.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_canfd/canfd_master.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace
{

constexpr double kControlRateHz = 500.0;   // 500 Hz 对应 2 ms 周期
constexpr int kControlPeriodMs = 2;        // 与 kControlRateHz 匹配
constexpr int kReadyPollMs = 10;           // 启动阶段轮询间隔, 避免空转占满 CPU
constexpr int kDisableDrainMs = 20;        // 留出数拍让泵线程将断使能帧发上总线
constexpr int kRunCycles = 1000;           // 500 Hz 下持续运行 2 s
constexpr double kTargetPositionRad = 0.5; // 示例目标角 [rad]
constexpr double kDefaultKp = 45.0;        // 达妙全臂最弱关节保守保持刚度 [Nm/rad]
constexpr double kDefaultKd = 2.0;         // 保守保持阻尼 [Nm·s/rad]
constexpr double kMaxKp = 100.0;           // 示例刚度上限, 防止异常输入打满电流
constexpr double kMaxKd = 5.0;             // 达妙协议阻尼量程上界

} // namespace

int main(int argc, char ** argv)
{
	unistackbot_common::ULogSession log_session;
	log_session.startConsole();
	using namespace unistackbot_bus;
	using namespace unistackbot_protocol;
	using namespace unistackbot_statemachine;

	std::string endpoint = "can0";
	if (argc > 1 && argv[1][0] != '\0')
	{
		endpoint = argv[1];
	}

	// 组合根启动期显式注册总线工厂, 避免运行期动态注册
	(void)unistackbot_canfd::registerToMasterFactory();
	std::unique_ptr<MasterBase> master = createMaster("canfd");
	if (!master)
	{
		ULOG_ERROR("createMaster(\"canfd\") failed");
		return 1;
	}

	MasterConfig config;
	config.endpoint = endpoint;
	config.rate_hz = kControlRateHz;

	NodeSpec joint1;
	joint1.id = 1;
	joint1.protocol = "dm4310";
	joint1.statemachine = "dm4310";
	joint1.ratio = 1.0;
	joint1.can_send_id = 0x01;
	joint1.can_recv_id = 0x11;
	joint1.default_kp = kDefaultKp;
	joint1.default_kd = kDefaultKd;
	joint1.max_kp = kMaxKp;
	joint1.max_kd = kMaxKd;
	config.nodes.push_back(joint1);

	if (!master->start(config))
	{
		ULOG_ERROR("master->start(%s) failed", endpoint.c_str());
		return 1;
	}

	// 等首帧反馈确认设备在线后再发使能意图, 避免无锚定状态盲目上电
	while (master->state() == NeutralState::kUnknown)
	{
		std::this_thread::sleep_for(std::chrono::milliseconds(kReadyPollMs));
	}
	master->enable(joint1.id);

	std::vector<NodeCommand> commands(1);
	std::vector<NodeSnapshot> snapshots(1);

	for (int cycle = 0; cycle < kRunCycles; ++cycle)
	{
		commands[0].mode = NodeMode::kRun;
		commands[0].position = kTargetPositionRad;
		commands[0].speed = 0.0;
		commands[0].kp = kDefaultKp;
		commands[0].kd = kDefaultKd;
		commands[0].tau = 0.0;

		master->publishCommand(commands);

		if (master->takeState(snapshots) && snapshots[0].valid)
		{
			ULOG_INFO("pos=%.4f vel=%.4f state=%s", snapshots[0].feedback.position, snapshots[0].feedback.speed, toText(snapshots[0].state));
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(kControlPeriodMs));
	}

	// 停线程前先发断使能并等待数拍落线, 避免驱动器突然失去控制帧
	master->disable(joint1.id);
	std::this_thread::sleep_for(std::chrono::milliseconds(kDisableDrainMs));
	master->stop();
	return 0;
}
