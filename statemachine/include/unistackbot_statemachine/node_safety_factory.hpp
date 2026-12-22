#ifndef UNISTACKBOT_STATEMACHINE__NODE_SAFETY_FACTORY_HPP_
#define UNISTACKBOT_STATEMACHINE__NODE_SAFETY_FACTORY_HPP_

#include "unistackbot_statemachine/node_safety.hpp"

#include <memory>
#include <string>
#include <vector>

namespace unistackbot_statemachine
{

// Register before any factory lookup can run concurrently. Existing keys are never overwritten.
[[nodiscard]] bool registerNodeSafety(const std::string & name, std::unique_ptr<NodeSafety> (*maker)());

[[nodiscard]] std::unique_ptr<NodeSafety> createNodeSafety(const std::string & name);

[[nodiscard]] std::vector<std::string> availableNodeSafetyMachines();

} // namespace unistackbot_statemachine

#endif // UNISTACKBOT_STATEMACHINE__NODE_SAFETY_FACTORY_HPP_
