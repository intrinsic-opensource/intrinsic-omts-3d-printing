// Copyright 2026. Licensed under the MIT License (see License.md).
//
// The realtime cores a module process falls back to when its configuration
// names none: the kernel command line's `rcu_nocbs=` set (what intrinsic-core's
// own module main and ICON read; setup_realtime.sh writes it), else the
// `isolcpus=` set (the same cores on a host the script set up; flag words such
// as managed_irq and domain are skipped).
#ifndef ICON_TELEOP_HARDWARE_MODULES_ACTUATOR_CHAIN_REALTIME_CORES_HPP_
#define ICON_TELEOP_HARDWARE_MODULES_ACTUATOR_CHAIN_REALTIME_CORES_HPP_

#include <cstdlib>
#include <string>
#include <vector>

namespace icon_teleop {

// The CPUs of `<key>=` on a kernel command line ("2,3", "2-3", or with flag
// words first: "managed_irq,domain,2,3"); every occurrence counts. Empty when
// the key is absent.
inline std::vector<int> CpusFromCommandLine(const std::string& cmdline, const std::string& key) {
  std::vector<int> cpus;
  const std::string needle = key + "=";
  std::size_t pos = 0;
  while ((pos = cmdline.find(needle, pos)) != std::string::npos) {
    if (pos > 0 && cmdline[pos - 1] != ' ') {
      ++pos;
      continue;
    }
    pos += needle.size();
    const std::size_t end = cmdline.find_first_of(" \n", pos);
    const std::string list = cmdline.substr(pos, end == std::string::npos ? std::string::npos : end - pos);
    std::size_t item = 0;
    while (item <= list.size()) {
      const std::size_t comma = list.find(',', item);
      const std::string token = list.substr(item, comma == std::string::npos ? std::string::npos : comma - item);
      if (!token.empty() && token.find_first_not_of("0123456789-") == std::string::npos) {
        const std::size_t dash = token.find('-');
        const int first = std::atoi(token.substr(0, dash).c_str());
        const int last = dash == std::string::npos ? first : std::atoi(token.substr(dash + 1).c_str());
        for (int cpu = first; cpu <= last; ++cpu) cpus.push_back(cpu);
      }
      if (comma == std::string::npos) break;
      item = comma + 1;
    }
  }
  return cpus;
}

// The fallback order of a module without `realtime_cores`: rcu_nocbs, then isolcpus.
inline std::vector<int> IsolatedCpus(const std::string& cmdline) {
  std::vector<int> cpus = CpusFromCommandLine(cmdline, "rcu_nocbs");
  if (cpus.empty()) cpus = CpusFromCommandLine(cmdline, "isolcpus");
  return cpus;
}

}  // namespace icon_teleop

#endif  // ICON_TELEOP_HARDWARE_MODULES_ACTUATOR_CHAIN_REALTIME_CORES_HPP_
