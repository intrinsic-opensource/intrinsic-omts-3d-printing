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
