#include "unistackbot_bus/drive_stop.hpp"

#include <atomic>
#include <cassert>
#include <cstdio>

int main()
{
	using unistackbot_bus::DriveStop;
	std::atomic<std::uint64_t> intent{0};
	DriveStop drive_stop;
	drive_stop.postIntent(intent, 1);
	assert(DriveStop::intentValue(intent.load(), drive_stop.epoch()) == 1);
	drive_stop.latch();
	drive_stop.requestClear();
	const auto old_recovery = drive_stop.takeClear();
	drive_stop.latch();
	drive_stop.recover(old_recovery);
	assert(drive_stop.isLatched());
	assert(DriveStop::intentValue(intent.load(), drive_stop.epoch()) == 0);
	drive_stop.postIntent(intent, 2);
	assert(DriveStop::intentValue(intent.load(), drive_stop.epoch()) == 0);
	drive_stop.requestClear();
	drive_stop.recover(drive_stop.takeClear());
	assert(!drive_stop.isLatched());
	drive_stop.postIntent(intent, 2);
	assert(DriveStop::intentValue(intent.load(), drive_stop.epoch()) == 2);
	std::puts("PASS P0-3: newer stop generation cannot be cleared by an older recovery or intent");
}
