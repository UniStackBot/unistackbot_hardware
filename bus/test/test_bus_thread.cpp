#include "unistackbot_bus/bus_thread.hpp"

#include <cstdio>
#include <cstring>
#include <thread>

#include <pthread.h>
#include <sched.h>

int main()
{
	cpu_set_t allowed{};
	if (pthread_getaffinity_np(pthread_self(), sizeof(allowed), &allowed) != 0)
	{
		return 1;
	}
	int selected_cpu = 0;
	while (selected_cpu < CPU_SETSIZE && !CPU_ISSET(selected_cpu, &allowed))
	{
		++selected_cpu;
	}
	if (selected_cpu == CPU_SETSIZE)
	{
		return 2;
	}
	bool ok = false;
	std::thread pump(
		[&]()
		{
			unistackbot_bus::applyBusThread(selected_cpu, 20, "test_bus");
			const auto self = pthread_self();
			char name[16]{};
			int policy = 0;
			sched_param params{};
			cpu_set_t affinity{};
			ok = pthread_getname_np(self, name, sizeof(name)) == 0 && std::strcmp(name, "test_bus") == 0 && pthread_getaffinity_np(self, sizeof(affinity), &affinity) == 0 &&
				CPU_COUNT(&affinity) == 1 && CPU_ISSET(selected_cpu, &affinity) && pthread_getschedparam(self, &policy, &params) == 0 &&
				((policy == SCHED_OTHER && params.sched_priority == 0) || (policy == SCHED_FIFO && params.sched_priority == 20));
			std::printf("thread=%s cpu=%d requested=FIFO/20 actual_policy=%d priority=%d\n", name, selected_cpu, policy, params.sched_priority);
			unistackbot_bus::applyBusThread(-1, 0, "test_other");
			ok = ok && pthread_getschedparam(self, &policy, &params) == 0 && policy == SCHED_OTHER && params.sched_priority == 0;
		});
	pump.join();
	return ok ? 0 : 3;
}
