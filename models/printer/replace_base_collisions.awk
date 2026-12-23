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

# Replaces the base link's collision boxes, and the comments among them, in a
# printer SDF with the file `snippet`, keeping the front dial's boxes
# (col_front_dial*). Used by the printer_safe_box_sdf genrule
# (--//models/printer:collision=safe_box).
/<link name="base_link">/ { in_base = 1 }
in_base && /<\/visual>/ { past_visual = 1 }
in_base && /<collision name="/ {
  match($0, /name="[^"]*"/)
  name = substr($0, RSTART + 6, RLENGTH - 7)
  if (name !~ /^col_front_dial/) { skip = "collision" }
}
in_base && past_visual && !skip && /^[ \t]*<!--/ { skip = "comment" }
in_base && /<\/link>/ {
  while ((getline line < snippet) > 0) print line
  in_base = 0
  past_visual = 0
}
{ if (!skip) print }
skip == "collision" && /<\/collision>/ { skip = "" }
skip == "comment" && /-->/ { skip = "" }
