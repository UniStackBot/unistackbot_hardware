#ifndef UNISTACKBOT_UDP_BOARD__UDP_MASTER_HPP_
#define UNISTACKBOT_UDP_BOARD__UDP_MASTER_HPP_
/*
 * UdpMaster —— MasterBase 第三实现 (2026-11-02 总线/协议拆分; serial/canfd 同款组织):
 * 总线骨架只留 IO 工程 (socket/总线循环/交换), 协议内芯住 unistackbot_protocol
 * (board_protocol V2 槽位换算族), 状态机住 unistackbot_statemachine (BoardSafety 臂 /
 * BoardChassisSafety bus4, A批 R4 分置)。
 *
 * **V2 (2026-11-04 评审 §12 批)**: encodeBoardControlV2/decodeBoardResponseV2, 槽位表
 * + 每总线模式字来自 MasterConfig (装配层建, validateBoardLayout 强制), 主站零机型知识。
 *
 * **A批 (2026-11-04 评审 §17.2, mos_design_review R1-R6/R9/R11)**:
 *   R11 收包   = 每个 UDP 数据报独立校验 (来源/精确 474B——1024B scratch 区分超长截断/
 *               id/布局解码) 后才提交; 拒绝包不覆盖已接受字节; 接收预算 8 报/拍。
 *   R6 单写者  = 外部 enable/disable/clearFault/quickStop 只投递原子意图 (位图邮箱);
 *               泵线程独占安全机 (消费意图/update/命令生成); state() 读泵发布的原子
 *               worst-of 快照。停止请求入邮箱不丢失。
 *   R3 三态    = 软停保持 (safety_stop=锚定实测位 kRun 零速, 不断能) / 驱动断能
 *               (disable, 显式操作员) / 通信失效 (失鲜冻结=最后锚定 pos+零速, 不重发
 *               非零速度旧目标)。quickStop 锁存**不被任何 enable 清除**; 锁存时命令流
 *               作废——恢复=显式 clearFault 事务 (复位拍+模式重握手+复位后合格帧) 完成
 *               时解锁并作废此前命令, 恢复后须新 publishCommand, 旧目标不复活。
 *   R5 清故障  = 事务条件: 复位拍完成后到达的合格帧 + error==0 + status≠0x7E 才
 *               confirm; 旧回包/超时/0x7E 持续不解锁; 清故障与重新使能分走。
 *   R4 能力    = bus4 反馈无使能位: BoardChassisSafety (干净帧→kReady 永不 kEnabled);
 *               bus4 节点运动授权 = 模式确认证据 (bus confirmed && kReady), 臂节点 =
 *               enable 位证据 (kEnabled)。解码底盘 mode=kStop 不占位宣称。
 *   R2 新鲜度  = NodeSnapshot {valid, stamp_ns}: 仅合格新反馈推进; 失鲜发布 valid=false
 *               (历史值供诊断不冒充当前观测); takeState = 新帧判断 (重读同一快照 false)。
 *   R9 确认    = 0x72 参数在册时逐电机确认 (status==0x72 见于该总线**全部**在册 PCL
 *               电机才 pcl_done); 模式字确认须该总线全部在册槽 status==word。
 *
 * endpoint: "dest_ip:dest_port[:bind_port]" (bind 缺省 = dest_port)。
 */
#include "sp_latest/spsc_exchange_buffer.hpp" // D1 FIX-4b: 槽所有权 CAS 交接 (无数据竞争)
#include "unistackbot_bus/bus_health.hpp"
#include "unistackbot_bus/bus_timing.hpp"
#include "unistackbot_bus/drive_stop.hpp"
#include "unistackbot_bus/master_base.hpp"
#include "unistackbot_protocol/board_protocol.hpp"
#include "unistackbot_statemachine/board_safety.hpp"
#include "unistackbot_statemachine/node_safety_factory.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <netinet/in.h>

namespace unistackbot_udp_board
{

class UdpMaster final : public unistackbot_bus::MasterBase
{
public:
	UdpMaster() = default;
	~UdpMaster() override;

	[[nodiscard]] bool start(const unistackbot_bus::MasterConfig & cfg) override;
	void stop() override;

	[[nodiscard]] unistackbot_bus::MasterTimingCapabilities timingCapabilities() const override;
	[[nodiscard]] bool syncRead(std::vector<unistackbot_bus::NodeSnapshot> & out) override;
	void syncWrite(const unistackbot_protocol::NodeCommand * commands, std::size_t count) override;
	using MasterBase::syncWrite;

	void publishCommand(const unistackbot_protocol::NodeCommand * cmds, std::size_t n) override;
	[[nodiscard]] bool takeState(std::vector<unistackbot_bus::NodeSnapshot> & out) override;

	// 意图接口 (A批 R6: 只投递原子邮箱, 泵下一拍消费; 跨线程可见不丢失)。
	// quickStop 锁存的唯一出口 = clearFault 复位事务完成 (R3)——单节点 enable 不清。
	void quickStop() override
	{
		drive_stop_.latch();
	}
	void enable(std::uint8_t node_id) override;
	void disable(std::uint8_t node_id) override;
	void clearFault() override;
	[[nodiscard]] unistackbot_statemachine::NeutralState state() const override;
	[[nodiscard]] unistackbot_bus::BusHealthSnapshot busHealth() const override;

	[[nodiscard]] unistackbot_bus::ParamStatus readParameter(std::uint8_t, std::uint32_t, std::uint64_t &, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported; // 板协议无慢通道
	}
	[[nodiscard]] unistackbot_bus::ParamStatus writeParameter(std::uint8_t, std::uint32_t, std::uint64_t, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported;
	}

	// 组合根注册 ("udp" 进 createMaster 工厂; serial 同款显式调用)
	[[nodiscard]] static bool registerToMasterFactory();

	// 诊断面 (测试/E2E 证据; 快照读, 非契约接口)
	struct BoardDiagnostics
	{
		std::uint8_t word[4] = {0, 0, 0, 0}; // 配置的每总线模式字
		bool pcl_done[4] = {false, false, false, false};
		bool confirmed[4] = {false, false, false, false};
		std::uint64_t tx_failed = 0;
		std::uint64_t rx_frames = 0;  // 合格反馈帧计数
		std::uint64_t last_rx_ns = 0; // 最近合格反馈时刻 (0=从未)
		bool fresh = false;           // 反馈是否在新鲜窗口内
		bool stop_latched = false;    // quickStop 锁存 (A批 R3)
	};
	[[nodiscard]] BoardDiagnostics diagnostics() const;

	[[nodiscard]] unistackbot_bus::BusTimingStats timingStats() const override
	{
		return timing_.snapshot();
	}

private:
	void pumpMain();
	void applyIntents();
	bool stepRead(std::uint64_t now);
	void stepWrite(std::uint64_t now, const unistackbot_protocol::NodeCommand * commands, std::uint64_t sequence, std::uint64_t published_ns);
	[[nodiscard]] bool openSocket(const std::string & endpoint);

	[[nodiscard]] bool sendFrame(const std::uint8_t * data, std::size_t size);
	void postIntent(std::uint8_t node_id, std::uint64_t intent);

private:
	unistackbot_bus::BusTiming timing_;
	std::uint64_t cmd_publish_ns_ = 0;
	// 装配态
	std::size_t node_count_{0};
	std::vector<std::unique_ptr<unistackbot_statemachine::NodeSafety>> safety_;
	unistackbot_protocol::BoardLayout layout_;
	std::vector<unistackbot_bus::NodeSpec> nodes_;
	std::chrono::nanoseconds period_{0};
	std::uint64_t feedback_timeout_ns_{500000000}; // 反馈新鲜度上限 (cfg 覆写)
	int pump_prio_{85};
	int pump_cpu_{2};
	// 每总线模式握手状态 (pump 线程私有)
	std::uint8_t word_[4] = {0, 0, 0, 0};
	bool pcl_wanted_[4] = {false, false, false, false};
	bool pcl_pending_[4] = {false, false, false, false};
	bool pcl_done_[4] = {false, false, false, false};
	bool confirmed_[4] = {false, false, false, false};
	// R9: 每总线在册槽数 (确认须全部在册槽 status==word, 非任一)
	std::size_t bus_slots_[4] = {0, 0, 0, 0};
	std::size_t bus_pcl_slots_[4] = {0, 0, 0, 0};
	unistackbot_protocol::PclParam pcl_params_[unistackbot_protocol::kArmBusCount][unistackbot_protocol::kArmMotorsPerBus] = {};
	// IO
	int socket_fd_{-1};
	struct sockaddr_in board_addr_{};
	std::uint16_t bind_port_{0};
	// 总线线程
	std::thread pump_thread_;
	bool external_driven_ = false;
	bool recovered_this_cycle_ = false;
	std::size_t rx_cap_ = 8;
	std::uint64_t direct_sequence_ = 0;
	std::atomic<bool> running_{false};
	// ── 意图邮箱 (A批 R6: 外部线程只写此处; 泵消费后清零) ──
	unistackbot_bus::DriveStop drive_stop_;
	unistackbot_bus::BusHealthTracker health_;
	std::array<std::atomic<std::uint64_t>, 64> intents_{};
	std::atomic<std::uint64_t> tx_failed_{0};
	// ── 泵发布的观测快照 (外部只读) ──
	std::atomic<std::uint64_t> rx_count_{0};
	std::atomic<std::uint64_t> last_rx_ns_{0};
	std::atomic<std::uint8_t> worst_state_{0}; // NeutralState (泵 worst-of 聚合)
	std::atomic<std::uint8_t> pcl_done_bits_{0};
	std::atomic<std::uint8_t> confirmed_bits_{0};
	// 交换 (装配期定容, 元素=单节点, 容量=节点数; canfd 同款)
	unistackbot_common::SpscExchangeBuffer<unistackbot_protocol::NodeCommand> command_channel_;
	unistackbot_common::SpscExchangeBuffer<unistackbot_bus::NodeSnapshot> state_channel_;
	// 总线循环暂存 (pump 私有)
	std::vector<unistackbot_protocol::NodeCommand> received_commands_;
	std::vector<unistackbot_protocol::NodeFeedback> feedback_frames_;
	std::vector<unistackbot_bus::NodeSnapshot> snapshots_;
	std::vector<unistackbot_protocol::NodeCommand> idle_;
	std::vector<unistackbot_protocol::NodeCommand> effective_commands_; // 门控后实际下发 (冻结锚来源)
	std::vector<std::uint8_t> node_bus_;                                // 节点→总线 (布局)
	std::vector<bool> node_chassis_;                                    // R4: bus4 节点 (无使能位语义)
	std::uint64_t last_cmd_seq_{0};
	std::uint64_t invalidated_cmd_seq_{0}; // R3: 恢复完成时作废的命令流序号
	std::uint64_t last_state_seq_{0};      // R2: takeState 新帧判断
	bool prev_fresh_{false};
	std::uint64_t observed_stop_epoch_{0};
	std::uint64_t recovery_epoch_{unistackbot_bus::DriveStop::kNoRequest};
	std::uint64_t command_cutoff_ns_{0};
	int reset_beats_left_{0};          // R5: 复位拍剩余 (完成后记录 beat)
	std::uint64_t reset_done_beat_{0}; // R5: 此 beat 之后的合格帧才可 confirm
	std::uint64_t beat_{0};
	std::uint8_t tx_[278];
	std::uint8_t pcl_tx_[278];
	std::uint8_t scratch_[1024]; // R11: 大接收缓冲 (区分恰好 474 与超长截断)
};

} // namespace unistackbot_udp_board
#endif // UNISTACKBOT_UDP_BOARD__UDP_MASTER_HPP_
