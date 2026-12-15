// Copyright 2026. Licensed under the MIT License (see License.md).
#include "hardware_modules/actuator_chain/realtime_cores.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace icon_teleop {
namespace {

TEST(CpusFromCommandLine, ReadsListsRangesAndFlagWords) {
  EXPECT_EQ(CpusFromCommandLine("quiet isolcpus=2,3 splash", "isolcpus"), (std::vector<int>{2, 3}));
  EXPECT_EQ(CpusFromCommandLine("isolcpus=2-4\n", "isolcpus"), (std::vector<int>{2, 3, 4}));
  EXPECT_EQ(CpusFromCommandLine("BOOT_IMAGE=x isolcpus=managed_irq,domain,3,4,5 rcu_nocbs=3,4,5", "isolcpus"),
            (std::vector<int>{3, 4, 5}));
  EXPECT_EQ(CpusFromCommandLine("rcu_nocbs=5 nohz_full=5", "rcu_nocbs"), (std::vector<int>{5}));
}

TEST(CpusFromCommandLine, IgnoresAbsentAndEmbeddedKeys) {
  EXPECT_TRUE(CpusFromCommandLine("quiet splash", "isolcpus").empty());
  EXPECT_TRUE(CpusFromCommandLine("xisolcpus=2", "isolcpus").empty());
  EXPECT_TRUE(CpusFromCommandLine("isolcpus=managed_irq,domain", "isolcpus").empty());
}

TEST(IsolatedCpus, PrefersRcuNocbsThenIsolcpus) {
  // What setup_realtime.sh writes: both name the same cores.
  EXPECT_EQ(IsolatedCpus("isolcpus=managed_irq,domain,3,4,5 intel_pstate=disable rcu_nocbs=3,4,5 irqaffinity=0,1,2"),
            (std::vector<int>{3, 4, 5}));
  // A host with only isolcpus (an older profile).
  EXPECT_EQ(IsolatedCpus("isolcpus=2,3"), (std::vector<int>{2, 3}));
  // rcu_nocbs wins when the two differ: it is what ICON reads.
  EXPECT_EQ(IsolatedCpus("isolcpus=1-5 rcu_nocbs=3"), (std::vector<int>{3}));
  EXPECT_TRUE(IsolatedCpus("ro quiet").empty());
}

}  // namespace
}  // namespace icon_teleop
