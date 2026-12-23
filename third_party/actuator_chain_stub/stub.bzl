# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The stub's targets: a cc_library whose only source cannot be built."""

load("@rules_cc//cc:cc_library.bzl", "cc_library")

MESSAGE = " ".join([
    "This is the stand-in for the private actuator_chain library",
    "(third_party/actuator_chain_stub). To build the real reBot hardware",
    "module, clone open-actuator/strang_prototype next to this repository as",
    "../actuator_chain and build from the root of this repository with",
    "--config=rebot_real (hardware_modules/actuator_chain/README.md).",
])

def actuator_chain_stub(name):
    """A cc_library `name` that analyses but fails to build with MESSAGE."""
    native.genrule(
        name = name + "_missing",
        outs = [name + "_missing.cc"],
        cmd = "echo '%s' >&2; exit 1" % MESSAGE,
    )
    cc_library(
        name = name,
        srcs = [":" + name + "_missing"],
        visibility = ["//visibility:public"],
    )
