#ifndef UNISTACKBOT_BUS__BUS_THREAD_HPP_
#define UNISTACKBOT_BUS__BUS_THREAD_HPP_

#include "rt_tune/rt_tune.hpp"

namespace unistackbot_bus
{

// Called once at pump entry. ThreadSpec drops inherited RT policy before applying this bus's settings.
inline void applyBusThread(int cpu_affinity, int thread_priority, const char * name)
{
	using unistackbot_common::rt_tune::SchedPolicy;
	unistackbot_common::rt_tune::ThreadSpec spec;
	if (thread_priority > 0)
	{
		spec.policy = SchedPolicy::kFifo;
		spec.priority = thread_priority;
	}
	spec.cpu = cpu_affinity;
	spec.name = name;
	(void)unistackbot_common::rt_tune::apply(spec);
}

} // namespace unistackbot_bus

#endif
