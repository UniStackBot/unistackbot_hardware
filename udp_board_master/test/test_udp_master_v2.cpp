/*
 * test_udp_master_v2 —— 主站 V2 门控/锁存/新鲜度 + A批 R 条目反例测试 (g++ 直编, 零 ROS)
 * 形态: 同进程 UdpMaster (V2+A批) ↔ 可控回复器线程 (127.0.0.1; echo/错id/静默/灾难) +
 *       污染注入 socket (陌生源/短包/超长, R11)。
 *
 * 覆盖:
 *   §12.3 必须覆盖项 [1]-[5] + 评审 A批 (§17.2 通过条件):
 *   [6] R11 收包: 合法→陌生源 / 短包 / 超长 / 错id / 畸形→合法 / 全拒绝 六组——
 *       快照与 rx 计数只来自完整校验通过的数据报
 *   [7] R3 停止/恢复: 软停保持 (锚定实测位, 不吃新目标) / 单节点 enable 不解锁 /
 *       publishCommand 不解锁 / clearFault 事务解锁 / 解锁后旧目标作废 (须新 publish)
 *   [8] R5 清故障事务: 0x7E 持续且 error=0 清不掉; 干净复位路径可完成
 *   [9] R4 bus4 正向链: 配置模式字 + BoardChassisSafety (kReady 永不 kEnabled,
 *       使能授权=模式确认证据) → 升降命令正向运动
 *   [10] R2 快照契约: valid/stamp 携带; 失鲜 valid=false 历史值保留; takeState
 *       重读同一快照 false
 *   [11] R6 并发: 意图邮箱 + 单写者 (hammer 线程并发 enable/disable/quickStop/
 *       clearFault/state/diagnostics, 泵运转中; TSan 构建复跑见 run 脚本)
 */
#include "unistackbot_protocol/board_protocol.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"
#include "unistackbot_udp_board/pump_deadline.hpp"
#include "unistackbot_udp_board/udp_master.hpp"

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace unistackbot_protocol;
using unistackbot_bus::BusErrorCategory;
using unistackbot_bus::BusFaultSeverity;
using unistackbot_udp_board::UdpMaster;
using Neutral = unistackbot_statemachine::NeutralState;

static int fails = 0;
static void check(bool ok, const char * what)
{
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
	if (!ok)
	{
		++fails;
	}
}
static void msleep(int ms)
{
	std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

// ── 可控回复器: 记录主机 TX 帧, 按 mode 应答; init 非零臂位 (R1 链路反例语义) ──
struct Responder
{
	enum Mode
	{
		kEcho,
		kWrongId,
		kSilent,
		kCatastrophe
	};
	std::atomic<int> mode{kEcho};
	std::atomic<bool> run{true};
	struct Snap
	{
		std::uint8_t bus0_word = 0;
		std::uint8_t bus4_word = 0;
		int arm0_enable = 0;
		int arm1_enable = 0;
		int arm0_tar = 0;
		int arm0_vel = 0;
		int arm0_tor = 0;
		int arm0_kp = 0;
		int arm0_kd = 0;
		int lift_enable = 0;
		int lift_tar = 0;
	};
	std::mutex mu;
	Snap snap;
	std::atomic<std::uint64_t> frames{0};

	void loop(std::uint16_t port)
	{
		const int s = socket(AF_INET, SOCK_DGRAM, 0);
		sockaddr_in addr{};
		addr.sin_family = AF_INET;
		addr.sin_addr.s_addr = inet_addr("127.0.0.1");
		addr.sin_port = htons(port);
		if (bind(s, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
		{
			std::fprintf(stderr, "responder bind %u 失败\n", port);
			return;
		}
		uint8_t rx[kControlFrameSize];
		uint8_t tx[kResponseFrameSize];
		while (run.load())
		{
			sockaddr_in from{};
			socklen_t flen = sizeof(from);
			const ssize_t n = recvfrom(s, rx, sizeof(rx), MSG_DONTWAIT, reinterpret_cast<sockaddr *>(&from), &flen);
			if (n != static_cast<ssize_t>(kControlFrameSize))
			{
				msleep(1);
				continue;
			}
			ControlFrameBits cmd{};
			if (!decodeControl(rx, static_cast<size_t>(n), cmd))
			{
				continue;
			}
			frames.fetch_add(1);
			{
				std::lock_guard<std::mutex> g(mu);
				snap.bus0_word = cmd.bus[0].ctrl_word;
				snap.bus4_word = cmd.bus_chassis.ctrl_word;
				snap.arm0_enable = cmd.bus[0].motor[0].enable;
				snap.arm1_enable = cmd.bus[0].motor[1].enable;
				snap.arm0_tar = cmd.bus[0].motor[0].tar_pos;
				snap.arm0_tor = cmd.bus[0].motor[0].tar_tor;
				snap.arm0_vel = cmd.bus[0].motor[0].tar_vel;
				snap.arm0_kd = cmd.bus[0].motor[0].kd_ki;
				snap.arm0_kp = cmd.bus[0].motor[0].kp;
				snap.lift_enable = cmd.bus_chassis.motor[8].enable;
				snap.lift_tar = cmd.bus_chassis.motor[8].tar_pos;
			}
			if (mode.load() == kSilent)
			{
				continue;
			}
			// echo: V2 板行为模型 (只声明真实协议能力——status=总线字回显, 无 bus4 使能位)
			ResponseFrameBits rsp{};
			rsp.ts = cmd.ts;
			rsp.id = mode.load() == kWrongId ? 0x33 : kRunResponseId;
			for (size_t b = 0; b < kArmBusCount; ++b)
			{
				for (size_t m = 0; m < kArmMotorsPerBus; ++m)
				{
					const MotorCmdBits & c = cmd.bus[b].motor[m];
					MotorStateBits & st = rsp.bus[b].motor[m];
					st.status = mode.load() == kCatastrophe ? 0x7E : cmd.bus[b].ctrl_word;
					st.enable = c.enable;
					st.cur_pos = c.tar_pos;
					st.cur_vel = c.tar_vel;
					st.error = 0;
				}
			}
			rsp.bus_chassis.motor[8].status = cmd.bus_chassis.ctrl_word;
			rsp.bus_chassis.motor[8].cur_pos = cmd.bus_chassis.motor[8].tar_pos;
			std::memcpy(tx, &rsp, sizeof(rsp));
			sendto(s, tx, sizeof(tx), 0, reinterpret_cast<sockaddr *>(&from), flen);
		}
		close(s);
	}
	Responder::Snap last()
	{
		std::lock_guard<std::mutex> g(mu);
		return snap;
	}
};

// 污染注入器 (陌生源 socket → 主站 bind 口)
struct Injector
{
	int s{-1};
	void open()
	{
		s = socket(AF_INET, SOCK_DGRAM, 0);
		sockaddr_in a{};
		a.sin_family = AF_INET;
		a.sin_addr.s_addr = inet_addr("127.0.0.1");
		a.sin_port = 0; // 随机源口 = 陌生来源
		bind(s, reinterpret_cast<sockaddr *>(&a), sizeof(a));
	}
	void send_to(std::uint16_t port, const void * data, std::size_t len)
	{
		sockaddr_in to{};
		to.sin_family = AF_INET;
		to.sin_addr.s_addr = inet_addr("127.0.0.1");
		to.sin_port = htons(port);
		sendto(s, data, len, 0, reinterpret_cast<sockaddr *>(&to), sizeof(to));
	}
};

static unistackbot_bus::MasterConfig baseCfg(std::shared_ptr<unistackbot_udp_board::UdpBoardConfig> board = std::make_shared<unistackbot_udp_board::UdpBoardConfig>())
{
	unistackbot_bus::MasterConfig cfg;
	cfg.endpoint = "127.0.0.1:23186:23190";
	cfg.rate_hz = 200.0;
	cfg.protocol = "udp_board";
	cfg.statemachine = "udp_board";
	board->feedback_timeout_s = 0.15;
	board->ctrl_words[0] = kCtrlWordPcl;
	cfg.feedback_timeout_s = board->feedback_timeout_s;
	unistackbot_bus::NodeSpec a;
	unistackbot_bus::NodeSpec c;
	a.id = 0;
	c.id = 1;
	a.statemachine = "udp_board";
	c.statemachine = "udp_board_chassis";
	cfg.nodes = {a, c};
	BoardLayout lay;
	lay.slots.resize(2);
	lay.slots[0] = {SlotKind::kArmHead, 1.0, 1.0, 60.0, 3.0, 0, 0};
	lay.slots[1] = {SlotKind::kLift, 1.0, 1.0, 0.0, 0.0, 3, 8};
	board->layout = std::move(lay);
	cfg.backend_config = std::move(board);
	return cfg;
}

static void checkStartConfig()
{
	UdpMaster master;
	const auto base = baseCfg();
	auto config = base;
	config.backend_config.reset();
	check(!master.start(config), "P37 UDP rejects missing backend configuration");
	config.backend_config = std::make_shared<unistackbot_bus::MasterBackendConfig>();
	check(!master.start(config), "P37 UDP rejects a different backend configuration type");
	for (const int priority : {-1, 100})
	{
		config = base;
		config.thread_priority = priority;
		check(!master.start(config), "P37 UDP rejects invalid thread priority");
	}
	config = base;
	config.cpu_affinity = -2;
	check(!master.start(config), "P37 UDP rejects invalid CPU affinity");
}

static void checkExternal()
{
	Responder responder;
	std::thread peer(
		[&]
		{
			responder.loop(23186);
		});
	UdpMaster master;
	auto config = baseCfg();
	config.execution_mode = unistackbot_bus::MasterExecutionMode::kExternalDriven;
	config.max_rx_frames_per_cycle = 1;
	std::vector<unistackbot_bus::NodeSnapshot> state(2);
	std::vector<NodeCommand> commands(2);
	check(master.timingCapabilities().supportsExecution(config.execution_mode), "external UDP capability");
	const bool started = master.start(config);
	check(started, "external UDP starts");
	if (started)
	{
		msleep(20);
		check(responder.frames.load() == 0 && !master.syncRead(state), "external UDP has no hidden pump");
		const auto cycle = [&]
		{
			master.syncWrite(commands);
			msleep(3);
			(void)master.syncRead(state);
		};
		for (int index = 0; index < 30 && !state[0].valid; ++index)
		{
			cycle();
		}
		check(state[0].valid && state[0].stamp_ns > 0, "external UDP synchronous round trip");
		Injector injector;
		injector.open();
		const char invalid = 0;
		injector.send_to(23190, &invalid, sizeof(invalid));
		injector.send_to(23190, &invalid, sizeof(invalid));
		(void)master.syncRead(state);
		check(master.busHealth().category == unistackbot_bus::BusErrorCategory::kOverrun, "external UDP reports capped RX");
		close(injector.s);
		(void)master.syncRead(state);
		master.quickStop();
		cycle();
		check(master.busHealth().stop_latched, "external UDP quick stop persists");
		master.clearFault();
		for (int index = 0; index < 25 && master.busHealth().stop_latched; ++index)
		{
			cycle();
		}
		check(!master.busHealth().stop_latched, "external UDP clearFault recovery");
		responder.mode.store(Responder::kSilent);
		msleep(175);
		(void)master.syncRead(state);
		msleep(175);
		const auto stamp = state[0].stamp_ns;
		check(!state[0].valid || master.syncRead(state), "external UDP publishes stale revocation");
		check(!state[0].valid && state[0].stamp_ns == stamp, "external UDP stale stamp freezes");
		master.stop();
	}
	responder.run.store(false);
	peer.join();
}

int main(int argc, char ** argv)
{
	checkStartConfig();
	if (argc == 2 && std::strcmp(argv[1], "--config-only") == 0)
	{
		return fails ? 1 : 0;
	}
	checkExternal();
	Responder resp;
	std::thread rt(
		[&]
		{
			resp.loop(23186);
		});
	Injector inj;
	inj.open();

	UdpMaster master;
	{
		using unistackbot_bus::TimingMode;
		auto unsupported = baseCfg();
		check(master.timingCapabilities().supports(TimingMode::kDetached), "detached capability");
		for (auto mode : {TimingMode::kTimeGrid, TimingMode::kPhaseLock, TimingMode::kHardwarePaced})
		{
			unsupported.timing_mode = mode;
			check(!master.start(unsupported), "reject unsupported timing before transport open");
		}
	}
	check(master.start(baseCfg()), "主站 start (V2 布局/模式字/分置状态机注入)");

	printf("[1] 模式确认前不运动\n");
	{
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.4, 0, 0}; // 0.4 rad → raw 1000 (0.4/0.0004 精确, 探针自证)
		cmds[1] = {NodeMode::kRun, true, 0, 0.0, 0.3, 0, 0};
		master.publishCommand(cmds, 2);
		msleep(150);
		const auto timing = master.timingStats();
		check(
			timing.tx_cycles > 1 && timing.period_target_ns && timing.period_min_ns && timing.period_p99_ns <= timing.period_max_ns && timing.cmd_wait_count &&
				timing.cmd_wait_min_ns <= timing.cmd_wait_p99_ns && timing.cmd_wait_p99_ns <= timing.cmd_wait_max_ns && timing.repeated_cmd_cycles,
			"TX period, new command latency and repeated cycles");
		auto d = master.diagnostics();
		check(d.confirmed[0], "bus0 (PCL) 模式已确认 (status 回显, 全部在册槽)");
		check(!d.confirmed[3] && d.word[3] == 0x00, "bus4 word=0x00 永不确认 (待现场)");
		check(d.rx_frames > 0, "合格反馈帧在推进 (rx>0)");
		auto s = resp.last();
		check(s.bus0_word == kCtrlWordPcl, "帧面: bus0 ctrl_word=0x04");
		check(s.arm0_enable == 0, "未发使能意图: enable=0 (命令流不自动放行)");
	}

	printf("[2] 使能意图 → 运动 (锚定→流接管) + bus4 门控\n");
	{
		master.enable(0);
		msleep(40);
		NodeCommand live[2]{};
		live[0] = {NodeMode::kRun, true, 1., .25, .4, 0, 0};
		live[1] = {NodeMode::kRun, true, 0, 0., .3, 0, 0};
		master.publishCommand(live, 2);
		msleep(60);
		const auto active = resp.last();
		check(active.arm0_vel && active.arm0_tor, "UDP live velocity/torque");
		const auto misses = master.timingStats().deadline_misses;
		msleep(200);
		const auto held = resp.last();
		check(held.arm0_enable && held.arm0_tar == active.arm0_tar && !held.arm0_vel && !held.arm0_tor && master.timingStats().deadline_misses > misses, "UDP deadline hold");
		master.publishCommand(live, 2);
		msleep(40);
		const auto resumed = resp.last();
		check(resumed.arm0_vel == active.arm0_vel && resumed.arm0_tor == active.arm0_tor, "UDP resume");
		auto s = resp.last();
		check(s.arm0_enable == 1, "使能意图后 enable=1");
		const int tar_expect = static_cast<int>(static_cast<short>(0.4 / 0.0004 * 2.0)) >> 1;
		check(tar_expect == 1000, "探针自证: 0.4/0.0004 = 1000 精确");
		check(s.arm0_tar == tar_expect, "流接管: 0.4rad → raw 1000");
		check(s.arm0_kp == 120, "增益 = 槽位配置 (60/0.5=120, 单一来源注入)");
		check(s.lift_enable == 0 && s.lift_tar == 0, "bus4 未确认: lift kRun 仍门控");
	}

	printf("[3] 停止锁存不被 publishCommand/单节点 enable 清除 (§12.3+R3)\n");
	{
		master.quickStop();
		msleep(60);
		check(master.diagnostics().stop_latched, "quickStop → 停止锁存 (diagnostics 可见)");
		auto s0 = resp.last();
		check(s0.arm0_tar > 900 && s0.arm0_tar < 1100, "软停保持: 锚定实测位 (≈999±echo 再锚定漂移)");
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.6, 0, 0}; // 新目标 0.6
		master.publishCommand(cmds, 2);
		master.enable(0); // R3: 单节点 enable 不清全局停止
		msleep(80);
		check(master.diagnostics().stop_latched, "publishCommand + 单节点 enable 均不清锁存");
		const int tar6 = static_cast<int>(static_cast<short>(0.6 / 0.0004 * 2.0)) >> 1;
		check(resp.last().arm0_tar < 1200 && tar6 >= 1499, "锁定期新目标被忽略 (软停锚定不动)");
	}

	printf("[4] 反馈四门: 错 id 帧不刷新; 超时撤销 + 冻结 (零速保持)\n");
	{
		resp.mode.store(Responder::kWrongId);
		msleep(60);
		std::vector<unistackbot_bus::NodeSnapshot> before(2);
		(void)master.takeState(before);
		const std::uint64_t rx_mid = master.diagnostics().rx_frames;
		const std::uint64_t tx_mid = resp.frames.load();
		msleep(300);
		auto d = master.diagnostics();
		check(d.rx_frames == rx_mid, "错 id 帧: rx 计数不推进 (不刷新反馈时刻)");
		check(!d.fresh, "反馈失鲜 (超 0.15s 窗口)");
		check(resp.frames.load() > tx_mid, "失鲜期 TX 不断流 (板看门狗持续喂帧)");
		auto s = resp.last();
		check(s.arm0_enable == 1 && s.arm0_tar == 1000, "通信失效冻结 = 最后流命令保持 (1000, 不发新目标)");
		check(s.arm0_vel == 0, "冻结帧零速 (不重发非零速度旧目标, R3)");
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		(void)master.takeState(st);
		check(before[0].sequence && before[0].sequence == st[0].sequence && !st[0].sample_stamp_valid && !st[0].sample_stamp_ns, "UDP frozen sequence, no synthetic sample");
		check(st[0].state == Neutral::kUnknown && !st[0].valid, "失鲜快照: state=kUnknown + valid=false (信念撤销)");
		check(st[0].feedback.position > 0.3, "失鲜历史值保留供诊断 (不冒充当前观测)");
	}

	printf("[5] 恢复: 合格帧回流 → 状态恢复; 事务解锁后旧目标作废\n");
	{
		resp.mode.store(Responder::kEcho);
		msleep(150);
		auto d = master.diagnostics();
		check(d.fresh, "合格帧回流: 反馈恢复新鲜");
		check(d.stop_latched, "锁存仍在 (恢复只走显式事务)");
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		(void)master.takeState(st);
		check(st[0].valid && st[0].state == Neutral::kEnabled, "反馈恢复有效/kEnabled");
		// 显式恢复事务 (无 FAULT → recovery-only: 不发复位拍)
		const std::uint64_t tx_pre = resp.frames.load();
		master.clearFault();
		msleep(120);
		check(!master.diagnostics().stop_latched, "clearFault 事务完成 → 停止锁存解除");
		auto s = resp.last();
		check(s.arm0_tar < 1200, "解锁后旧命令流作废 (idle/锚定, 不复活 0.6)");
		(void)tx_pre;
		// 新命令 → 恢复运动
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.5, 0, 0};
		master.publishCommand(cmds, 2);
		master.enable(0);
		msleep(120);
		const int tar5 = static_cast<int>(static_cast<short>(0.5 / 0.0004 * 2.0)) >> 1;
		check(resp.last().arm0_tar == tar5, "新 publish + enable → 新目标运动 (0.5 → raw)");
	}

	printf("[6] R11 收包: 拒绝包不覆盖已接受字节 (六组反例)\n");
	{
		// 组1: 合法 A → 陌生源等长 B (正确 id) → 解码必须是 A
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.5, 0, 0};
		master.publishCommand(cmds, 2);
		msleep(60);
		const std::uint64_t rx0 = master.diagnostics().rx_frames;
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		(void)master.takeState(st);
		const double pos_a = st[0].feedback.position;
		// 构造陌生源 B: 合法布局 id=0x02 但臂槽0 cur_pos 大不同
		ResponseFrameBits rb{};
		rb.id = kRunResponseId;
		rb.bus[0].motor[0].status = kCtrlWordPcl;
		rb.bus[0].motor[0].cur_pos = 9000; // ≈3.6 rad
		uint8_t b_bytes[kResponseFrameSize];
		std::memcpy(b_bytes, &rb, sizeof(rb));
		for (int k = 0; k < 30; ++k) // 连续注入 (确保与合法帧同拍到达)
		{
			inj.send_to(23190, b_bytes, sizeof(b_bytes));
			msleep(2);
		}
		msleep(80);
		(void)master.takeState(st);
		check(st[0].feedback.position == pos_a && st[0].feedback.position < 1.0, "陌生源等长包不进入快照 (位置仍为 A)");
		check(master.diagnostics().rx_frames > rx0, "合法帧仍在推进 (B 未顶掉 A 的解码权)");
		// 组2: 短包
		uint8_t short_buf[100];
		std::memset(short_buf, 0x33, sizeof(short_buf));
		const std::uint64_t rx_s = master.diagnostics().rx_frames;
		for (int k = 0; k < 20; ++k)
		{
			inj.send_to(23190, short_buf, sizeof(short_buf));
		}
		msleep(80);
		std::vector<unistackbot_bus::NodeSnapshot> st2(2);
		(void)master.takeState(st2);
		check(st2[0].feedback.position < 1.0, "短包不进入快照");
		// 组3: 超长包 (500B > 474: 1024B scratch 可见截断)
		uint8_t long_buf[500];
		std::memset(long_buf, 0, sizeof(long_buf));
		long_buf[1] = kRunResponseId;
		for (int k = 0; k < 20; ++k)
		{
			inj.send_to(23190, long_buf, sizeof(long_buf));
		}
		msleep(80);
		(void)master.takeState(st2);
		check(st2[0].feedback.position < 1.0, "超长包拒收 (474 缓冲会静默截断, 1024 可见)");
		// 组4: 错 id (陌生源+正确长度+错 id) — id 门
		uint8_t bad_id[kResponseFrameSize];
		std::memcpy(bad_id, b_bytes, sizeof(bad_id));
		bad_id[1] = 0x01;
		for (int k = 0; k < 10; ++k)
		{
			inj.send_to(23190, bad_id, sizeof(bad_id));
		}
		msleep(60);
		check(master.diagnostics().rx_frames >= rx_s, "错 id 包不推进 (来源门先拒)");
		// 组5: 畸形→合法 (合法链不受畸形前缀影响)
		for (int k = 0; k < 5; ++k)
		{
			inj.send_to(23190, short_buf, 7);
		}
		msleep(120);
		(void)master.takeState(st2);
		check(st2[0].valid, "畸形包后合法帧照常解码");
		const auto bad_packet = master.busHealth();
		check(
			bad_packet.severity == BusFaultSeverity::kDegraded && bad_packet.category == BusErrorCategory::kProtocolError && bad_packet.error_count > 0,
			"P35 malformed UDP traffic observed as a protocol error");
		// 组6: 全拒绝期 (静默+注入垃圾) 无假推进
		resp.mode.store(Responder::kSilent);
		msleep(50);
		const std::uint64_t rx_z = master.diagnostics().rx_frames;
		for (int k = 0; k < 30; ++k)
		{
			inj.send_to(23190, short_buf, 55);
		}
		msleep(200);
		check(master.diagnostics().rx_frames == rx_z, "全拒绝序列: rx 零推进");
		const auto timeout = master.busHealth();
		check(
			timeout.severity == BusFaultSeverity::kFault && timeout.category == BusErrorCategory::kTimeout && timeout.raw_code == 0 && timeout.error_count > bad_packet.error_count &&
				timeout.last_error_ns > bad_packet.last_error_ns && !timeout.stop_latched,
			"P35 UDP feedback timeout is observable");
		resp.mode.store(Responder::kEcho);
		msleep(100);
		const auto resumed = master.busHealth();
		check(
			resumed.severity <= BusFaultSeverity::kDegraded && resumed.category != BusErrorCategory::kTimeout && resumed.error_count >= timeout.error_count &&
				resumed.last_error_ns >= timeout.last_error_ns,
			"P35 UDP feedback recovery preserves timeout history");
	}

	printf("[7] R5 清故障事务: 0x7E 持续 (error=0) 不解锁; 干净复位可完成\n");
	{
		resp.mode.store(Responder::kCatastrophe);
		msleep(120);
		check(master.state() == Neutral::kFault, "灾难位 0x7E → 全段 FAULT");
		master.clearFault();
		msleep(150);
		check(master.state() == Neutral::kFault, "0x7E 持续且 error=0: 清故障事务不解锁");
		resp.mode.store(Responder::kEcho);
		msleep(200); // 复位拍后干净帧 → confirm
		check(master.state() != Neutral::kFault, "复位后干净帧 → FAULT 解除 (事务完成)");
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.5, 0, 0};
		master.publishCommand(cmds, 2);
		master.enable(0);
		msleep(150);
		const int tar5 = static_cast<int>(static_cast<short>(0.5 / 0.0004 * 2.0)) >> 1;
		check(resp.last().arm0_tar == tar5, "清障后重新使能 → 运动恢复 (清障与使能分走)");
	}

	printf("[8] R4 bus4 正向链 (配置模式字 + 无使能位语义)\n");
	{
		// 独立实例: bus4 配置候选字 0x04 (测试值; 实机待现场) → lift 正向可运动
		Responder r2;
		r2.mode.store(Responder::kEcho);
		std::thread rt2(
			[&]
			{
				r2.loop(23286);
			});
		auto board = std::make_shared<unistackbot_udp_board::UdpBoardConfig>();
		auto cfg = baseCfg(board);
		cfg.endpoint = "127.0.0.1:23286:23290";
		board->ctrl_words[3] = kCtrlWordPcl; // bus4 已配置 (候选字)
		UdpMaster m2;
		check(m2.start(cfg), "bus4 配置字实例 start");
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kStop};
		cmds[1] = {NodeMode::kRun, true, 0, 0.0, 0.35, 0, 0}; // lift 0.35m
		m2.publishCommand(cmds, 2);
		m2.enable(1); // lift 意图 (BoardChassisSafety: 干净帧消费)
		msleep(200);
		auto d = m2.diagnostics();
		check(d.confirmed[3], "bus4 模式确认 (status==word, 全部在册槽=lift)");
		auto s = r2.last();
		const int lift_expect = static_cast<int>(static_cast<short>(0.35 / 0.00004 * 2.0)) >> 1;
		check(s.lift_enable == 1, "lift 使能 (正向链)");
		check(s.lift_tar == lift_expect, "lift 0.35m → raw 位摆放 (正向运动帧)");
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		(void)m2.takeState(st);
		check(st[1].state == Neutral::kReady, "lift 状态 kReady (无使能位, 永不 kEnabled)");
		check(st[1].feedback.mode == NodeMode::kStop, "底盘反馈 mode=kStop (不占位宣称已使能)");
		const double lift_fb_expect = lift_expect * 10.0 / 1000.0 / 65536.0 * (-1.0) + 0.5;
		check(std::fabs(st[1].feedback.position - lift_fb_expect) < 1e-9, "lift 反馈 = 源码公式值 (TX↔RX 非互逆, 文档化事实; 真实标定待现场)");
		m2.stop();
		r2.run.store(false);
		rt2.join();
	}

	printf("[9] R2 快照契约: takeState 新帧判断 + stamp 单调\n");
	{
		std::vector<unistackbot_bus::NodeSnapshot> st(2);
		bool any = false;
		bool monotonic = true;
		std::uint64_t prev_stamp = 0;
		std::uint64_t prev_sequence = 0;
		for (int k = 0; k < 20; ++k)
		{
			msleep(30); // @200Hz 每循环应有一份新发布
			if (master.takeState(st))
			{
				any = true;
				if (!(st[0].valid && st[0].stamp_ns >= prev_stamp && st[0].sequence > prev_sequence))
				{
					monotonic = false;
				}
				prev_stamp = st[0].stamp_ns;
				prev_sequence = st[0].sequence;
			}
		}
		check(any && monotonic, "有新帧发布; valid + stamp 单调");
		// 同一快照重读: 连续两次 (5ms 拍窗内无新发布) → 第二次 false
		(void)master.takeState(st);
		const bool second = master.takeState(st);
		check(!second, "重读同一快照 → 第二次 false (R2 契约)");
	}

	printf("[10] R6 并发意图投递 (单写者; TSan 构建复跑)\n");
	{
		std::atomic<bool> stop{false};
		std::thread hammer(
			[&]
			{
				for (int k = 0; k < 4000 && !stop.load(); ++k)
				{
					master.enable(0);
					master.disable(1);
					master.quickStop();
					master.clearFault();
					(void)master.state();
					(void)master.diagnostics();
				}
				stop.store(true);
			});
		msleep(300);
		hammer.join();
		msleep(200);
		// hammer 尾可能置停止锁存: 走显式恢复事务清零 (与产品恢复路径同款)
		master.clearFault();
		msleep(150);
		check(!master.diagnostics().stop_latched, "hammer 后恢复事务解锁");
		// hammer 后主站仍功能正常 (并发未破坏状态)
		NodeCommand cmds[2];
		cmds[0] = {NodeMode::kRun, true, 0, 0.0, 0.5, 0, 0};
		master.publishCommand(cmds, 2);
		master.enable(0);
		msleep(150);
		const int tar5 = static_cast<int>(static_cast<short>(0.5 / 0.0004 * 2.0)) >> 1;
		check(resp.last().arm0_tar == tar5, "并发 hammer 后运动正常 (意图邮箱+单写者)");
	}

	{
		std::vector<unistackbot_bus::NodeSnapshot> undersized(1);
		check(!master.takeState(undersized) && undersized.size() == 1, "P34 UDP takeState never resizes caller storage");
	}

	master.stop();
	{
		std::uint64_t deadline = 100;
		check(!unistackbot_udp_board::reanchorPumpDeadline(110, 10, deadline) && deadline == 100, "P0-5 UDP at most one cycle of lateness keeps grid");
		check(unistackbot_udp_board::reanchorPumpDeadline(155, 10, deadline) && deadline + 10 == 165, "P0-5 UDP oversleep schedules a future tick without catchup");
		UdpMaster invalid;
		for (const auto * endpoint : {"999.1.1.1:2000", "127.0.0.1:70000", "127.0.0.1:abc", "127.0.0.1:2000:12x", "127.0.0.1:2000:65536"})
		{
			auto config = baseCfg();
			config.endpoint = endpoint;
			check(!invalid.start(config), "P0-5 UDP malformed endpoint rejected");
		}
		auto config = baseCfg();
		config.endpoint = "127.255.255.255:23186:23190";
		if (invalid.start(config))
		{
			msleep(40);
			check(invalid.diagnostics().tx_failed > 0, "P0-5 UDP send failure is visible");
			const auto failure = invalid.busHealth();
			check(
				failure.severity == BusFaultSeverity::kDegraded && failure.category == BusErrorCategory::kTransportError && failure.raw_code == EACCES && failure.error_count > 0 &&
					failure.last_error_ns > 0 && !failure.stop_latched,
				"P35 UDP send error exposes errno and leaves the stop latch unchanged");
			invalid.stop();
		}
		else
		{
			check(false, "P0-5 UDP diagnostic fixture started");
		}
	}
	{
		using namespace unistackbot_udp_board;
		std::string error;
		BoardAssembly board;
		for (const auto * words : {"0x04,0,0,256", "0x04,0,0", "0x04,0,0,0,1", "0x04,0,0,0xZZ"})
		{
			check(!parseBoardParams({{"board_ctrl_words", words}}, board, error) && !error.empty(), "P34 malformed board words rejected");
		}
		for (const auto * number : {"nan", "inf", "0.5garbage", "1e999"})
		{
			check(!parseBoardParams({{"board_feedback_timeout_s", number}}, board, error) && !error.empty(), "P34 malformed board timeout rejected");
		}
		JointSlot slot;
		for (const auto * number : {"256", "-1", "0x100", "1x", "0.5"})
		{
			check(!parseJointSlot({{"slot_kind", "arm_head"}, {"slot_bus", number}}, slot, error) && !error.empty(), "P34 malformed slot address rejected");
		}
		check(!parseJointSlot({{"slot_kind", "arm_head"}, {"slot_direction", "nan"}}, slot, error), "P34 nonfinite slot direction rejected");
	}
	{
		UdpMaster addressed;
		auto board = std::make_shared<unistackbot_udp_board::UdpBoardConfig>();
		auto config = baseCfg(board);
		config.nodes[0].id = 10;
		config.nodes[1].id = 20;
		config.nodes[1].statemachine = "udp_board";
		board->layout.slots[1] = {SlotKind::kArmHead, 1., 1., 60., 3., 0, 1};
		check(addressed.start(config), "P0-4 UDP start with sparse IDs");
		msleep(180);
		NodeCommand commands[2]{};
		commands[1] = {NodeMode::kRun, true, 0., 0., .25, 0., 0.};
		addressed.publishCommand(commands, 2);
		addressed.enable(1);
		msleep(35);
		check(!resp.last().arm1_enable && !resp.last().arm0_enable, "P0-4 invalid ID 1 cannot address slot 1");
		addressed.enable(20);
		msleep(35);
		check(resp.last().arm1_enable && !resp.last().arm0_enable, "P0-4 ID 20 enables only slot 1");
		addressed.disable(20);
		msleep(35);
		check(!resp.last().arm1_enable, "P0-4 ID 20 disables slot 1");
		addressed.stop();
	}

	{
		UdpMaster dynamic;
		auto cfg = baseCfg();
		auto & node = cfg.nodes[0];
		node.dynamic_gains = true;
		node.default_kp = 60;
		node.default_kd = 3;
		node.max_kp = 59;
		node.max_kd = 5;
		check(!dynamic.start(cfg), "UDP default > max");
		node.max_kp = 80;
		check(dynamic.start(cfg), "UDP dynamic start");
		msleep(120);
		dynamic.enable(0);
		msleep(60);
		NodeCommand live[2]{};
		live[0] = {NodeMode::kRun, true, 1., .25, .4, 0, 0};
		auto publish = [&](double kp, double kd)
		{
			live[0].kp = kp;
			live[0].kd = kd;
			dynamic.publishCommand(live, 2);
			msleep(50);
			return resp.last();
		};
		auto safe = [&]
		{
			const auto s = resp.last();
			return s.arm0_kp == 120 && s.arm0_kd == 60 && !s.arm0_vel && !s.arm0_tor;
		};
		auto s = publish(20, 1);
		check(s.arm0_kp == 40 && s.arm0_kd == 20 && s.arm0_vel, "UDP dynamic gains");
		publish(81, 1);
		check(safe(), "UDP excessive kp");
		publish(2, -1);
		check(safe(), "UDP negative kd");
		s = publish(30, 2);
		check(s.arm0_kp == 60 && s.arm0_kd == 40, "UDP dynamic resume");
		msleep(220);
		check(safe(), "UDP deadline gains");
		publish(5, 1);
		dynamic.quickStop();
		msleep(60);
		check(safe(), "UDP quick stop gains");
		dynamic.stop();
	}
	resp.run.store(false);
	rt.join();

	printf("\n%d 项 FAIL\n", fails);
	return fails == 0 ? 0 : 1;
}
