// Copyright 2026. Licensed under the MIT License (see License.md).
//
// ac_icon_hwm: the actuator chain ICON hardware module as an Intrinsic
// service process. The platform mounts a RuntimeContext (binary proto) at
// /etc/intrinsic/runtime_config.pb whose `config` is the instance's
// HardwareModuleConfig (or an icon_teleop.StandaloneHardwareModuleConfig holding
// one: a module Gazebo leaves to this pod in simulation); its `module_config` is a
// google.protobuf.StringValue holding the chain config text
// (icon/gen_default_config.py in the library writes it, flattened, so it carries
// no include). This main turns that into
// the library's ModuleRuntime and serves it (ServeUntilExit): the module name, the clock
// role (drives_realtime_clock), ICON's control rate, the realtime cores (the
// config's realtime_cores, else the kernel's rcu_nocbs set as intrinsic-core's
// own module main and ICON read it, else isolcpus: realtime_cores.hpp), and
// realtime scheduling in reality (not in simulation, where the pod has no
// realtime node). The entrypoint is [/dumb-init, --, /init_hwm, <binary>]
// with no arguments; the runtime context is INTRINSIC_RUNTIME_CONFIG's file,
// else the default path. init_hwm restarts the process on ICON's restart
// exit codes.
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "actuator_chain/config/chain_config.hpp"
#include "actuator_chain/config/config_file.hpp"
#include "actuator_chain/units.hpp"
#include "google/protobuf/wrappers.pb.h"
#include "grpcpp/grpcpp.h"
#include "hardware_modules/actuator_chain/realtime_cores.hpp"
#include "hardware_modules/actuator_chain/standalone_hardware_module_config.pb.h"
#include "icon/module_runtime.hpp"
#include "intrinsic/assets/services/proto/v1/service_state.grpc.pb.h"
#include "intrinsic/assets/services/proto/v1/service_state.pb.h"
#include "intrinsic/icon/hal/proto/hardware_module_config.pb.h"
#include "intrinsic/resources/proto/runtime_context.pb.h"

namespace {

namespace ac = actuator_chain;

const char* kDefaultRuntimeContext = "/etc/intrinsic/runtime_config.pb";

// The platform asks every service for its state on the pod's gRPC port
// (RuntimeContext.port): enabled while the runtime runs without a fatal fault.
class StateService final : public intrinsic_proto::services::v1::ServiceState::Service {
 public:
  void SetRuntime(ac::icon::ModuleRuntime* runtime) {
    std::lock_guard<std::mutex> lock(mutex_);
    runtime_ = runtime;
  }
  void SetError(std::string message) {
    std::lock_guard<std::mutex> lock(mutex_);
    error_ = std::move(message);
  }
  void SetSimulatedByGazebo() {
    std::lock_guard<std::mutex> lock(mutex_);
    simulated_by_gazebo_ = true;
  }
  grpc::Status GetState(grpc::ServerContext*, const intrinsic_proto::services::v1::GetStateRequest*,
                        intrinsic_proto::services::v1::SelfState* out) override {
    using intrinsic_proto::services::v1::SelfState;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!error_.empty()) {
      out->set_state_code(SelfState::STATE_CODE_ERROR);
      out->mutable_extended_status()->set_title("actuator chain module failed");
      out->mutable_extended_status()->mutable_user_report()->set_message(error_);
      return grpc::Status::OK;
    }
    if (simulated_by_gazebo_) {
      out->set_state_code(SelfState::STATE_CODE_ENABLED);
      return grpc::Status::OK;
    }
    if (runtime_ == nullptr) {
      out->set_state_code(SelfState::STATE_CODE_DISABLED);
      return grpc::Status::OK;
    }
    const ac::FaultRecord fault = runtime_->hardware_module().chain_module().fault();
    if (fault.severity == ac::FaultSeverity::kFatal) {
      out->set_state_code(SelfState::STATE_CODE_ERROR);
      out->mutable_extended_status()->set_title("actuator chain fault");
      out->mutable_extended_status()->mutable_user_report()->set_message(fault.message);
      return grpc::Status::OK;
    }
    out->set_state_code(SelfState::STATE_CODE_ENABLED);
    return grpc::Status::OK;
  }
  grpc::Status Enable(grpc::ServerContext*, const intrinsic_proto::services::v1::EnableRequest*,
                      intrinsic_proto::services::v1::EnableResponse*) override {
    return grpc::Status::OK;  // ICON enables motion; the service is up as long as it runs
  }
  grpc::Status Disable(grpc::ServerContext*, const intrinsic_proto::services::v1::DisableRequest*,
                       intrinsic_proto::services::v1::DisableResponse*) override {
    return grpc::Status::OK;
  }

 private:
  std::mutex mutex_;
  ac::icon::ModuleRuntime* runtime_{nullptr};
  std::string error_;
  bool simulated_by_gazebo_{false};
};

std::optional<std::string> ReadFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return std::nullopt;
  return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
}

}  // namespace

int main() {
  const char* env = std::getenv("INTRINSIC_RUNTIME_CONFIG");
  const std::string context_file = env != nullptr && *env != '\0' ? env : kDefaultRuntimeContext;
  const std::optional<std::string> bytes = ReadFile(context_file);
  if (!bytes.has_value()) {
    std::fprintf(stderr, "ac_icon_hwm: no runtime context at %s\n", context_file.c_str());
    return 2;
  }
  intrinsic_proto::config::RuntimeContext context;
  if (!context.ParseFromString(*bytes)) {
    std::fprintf(stderr, "ac_icon_hwm: %s is not a RuntimeContext\n", context_file.c_str());
    return 2;
  }
  // A StandaloneHardwareModuleConfig is a HardwareModuleConfig Gazebo leaves alone.
  intrinsic_proto::icon::HardwareModuleConfig module_config;
  icon_teleop::StandaloneHardwareModuleConfig standalone;
  if (context.config().UnpackTo(&standalone)) {
    module_config = standalone.module();
  } else if (!context.config().UnpackTo(&module_config)) {
    std::fprintf(stderr,
                 "ac_icon_hwm: the runtime context's config is %s, not a HardwareModuleConfig or an "
                 "icon_teleop.StandaloneHardwareModuleConfig\n",
                 context.config().type_url().c_str());
    return 2;
  }
  google::protobuf::StringValue text;
  if (!module_config.module_config().UnpackTo(&text) || text.value().empty()) {
    std::fprintf(stderr, "ac_icon_hwm: module_config must be a google.protobuf.StringValue holding the chain config\n");
    return 2;
  }
  const std::string name = module_config.name().empty() ? context.name() : module_config.name();
  if (name.empty()) {
    std::fprintf(stderr, "ac_icon_hwm: neither HardwareModuleConfig.name nor RuntimeContext.name names the module\n");
    return 2;
  }
  StateService state_service;
  std::unique_ptr<grpc::Server> state_server;
  if (context.port() > 0) {
    grpc::ServerBuilder builder;
    builder.AddListeningPort("0.0.0.0:" + std::to_string(context.port()), grpc::InsecureServerCredentials());
    builder.RegisterService(&state_service);
    state_server = builder.BuildAndStart();
    if (state_server == nullptr) std::fprintf(stderr, "ac_icon_hwm: the state service could not listen on %d\n", context.port());
  }
  // Until the module runs, a failure below is what the platform reports.
  auto fail = [&](int code, const std::string& message) {
    std::fprintf(stderr, "ac_icon_hwm: %s\n", message.c_str());
    state_service.SetError(message);
    if (state_server != nullptr) {
      state_server->Shutdown(std::chrono::system_clock::now() + std::chrono::seconds(1));
    }
    return code;
  };

  // In simulation a module whose config carries a simulation_module_config (the part only
  // Gazebo reads) is Gazebo's: the gazebo_simulator asset runs it in-process and serves its ICON
  // socket, so this pod (the device's sim image) only reports itself enabled until it is stopped.
  if (context.level() == intrinsic_proto::config::RuntimeContext::PHYSICS_SIM &&
      module_config.has_simulation_module_config()) {
    std::fprintf(stderr, "ac_icon_hwm: '%s' is simulated by Gazebo; this pod only reports its state\n",
                 name.c_str());
    state_service.SetSimulatedByGazebo();
    for (;;) pause();  // until the platform's SIGTERM ends the process
  }

  ac::ChainConfig config;
  if (const ac::Status s = ac::LoadChainConfigText(text.value(), name.c_str(), &config); !s.ok()) {
    return fail(2, "the chain config of '" + name + "': " + s.what());
  }

  ac::icon::ModuleRuntimeOptions options;
  options.name = name;
  options.clock = module_config.drives_realtime_clock() ? ac::icon::ClockRole::kDrive : ac::icon::ClockRole::kFollow;
  switch (module_config.control_rate_case()) {
    case intrinsic_proto::icon::HardwareModuleConfig::kControlFrequencyHz:
      options.icon_period_ns = ac::units::HzToPeriodNs(module_config.control_frequency_hz());
      break;
    case intrinsic_proto::icon::HardwareModuleConfig::kControlPeriodNs:
      options.icon_period_ns = module_config.control_period_ns();
      break;
    default:
      break;
  }
  // Realtime scheduling where the pod runs on the realtime node (reality);
  // simulation runs on any node. AC_ICON_REALTIME=0|1 overrides for a bench check.
  options.realtime = context.level() == intrinsic_proto::config::RuntimeContext::REALITY;
  if (const char* env = std::getenv("AC_ICON_REALTIME")) options.realtime = std::string(env) == "1";
  options.cpus.assign(module_config.realtime_cores().begin(), module_config.realtime_cores().end());
  if (options.cpus.empty()) options.cpus = icon_teleop::IsolatedCpus(ReadFile("/proc/cmdline").value_or(""));
  if (options.realtime && options.cpus.empty()) {
    return fail(2, "realtime without realtime cores: set HardwareModuleConfig.realtime_cores, or isolate cores "
                   "(intrinsic-core's setup_realtime.sh) so the kernel command line names them");
  }
  ac::icon::ServeHooks hooks;
  hooks.program = "ac_icon_hwm";
  hooks.start_note = ", resource " + context.name() +
                     (context.level() == intrinsic_proto::config::RuntimeContext::PHYSICS_SIM ? ", simulation" : ", reality");
  hooks.on_running = [&state_service](ac::icon::ModuleRuntime* runtime) { state_service.SetRuntime(runtime); };
  hooks.on_error = [&state_service](const std::string& message) { state_service.SetError(message); };
  const int exit_code = ac::icon::ServeUntilExit(config, options, hooks);
  if (state_server != nullptr) state_server->Shutdown(std::chrono::system_clock::now() + std::chrono::seconds(1));
  return exit_code;
}
