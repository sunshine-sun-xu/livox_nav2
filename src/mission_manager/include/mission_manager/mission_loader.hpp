#pragma once

#include <string>
#include <vector>

#include "mission_manager/mission_types.hpp"

namespace mission_manager
{

class MissionLoader
{
public:
  std::vector<MissionStep> load(const std::string & yaml_path) const;
};

}  // namespace mission_manager
