#pragma once

#include <string>
#include <vector>

#include "unistackbot_bus/master_base.hpp"

namespace unistackbot_bus {
struct BusConfigEntry {
    std::string name;
    RawBusSpec raw;
};

struct HardwareConfigDocument {
    std::vector<BusConfigEntry> buses;
};

// Startup only. On failure out is unchanged and error contains the diagnostic.
[[nodiscard]] bool loadHardwareConfigFile(const std::string & path, HardwareConfigDocument & out,
                                          std::string & error);
}  // namespace unistackbot_bus
