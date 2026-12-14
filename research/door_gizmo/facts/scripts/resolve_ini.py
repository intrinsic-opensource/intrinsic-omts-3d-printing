import collections
import re
import sys

path = sys.argv[1]
secs = collections.OrderedDict()
cur = None
for line in open(path, encoding="utf-8"):
  line = line.rstrip("\n")
  m = re.match(r"^\[(.+)\]\s*$", line)
  if m:
    cur = m.group(1)
    secs[cur] = collections.OrderedDict()
    continue
  if cur is None or not line.strip() or line.lstrip().startswith("#"):
    continue
  if "=" in line:
    k, v = line.split("=", 1)
    secs[cur][k.strip()] = v.strip()


def resolve(name, kind):
  key = f"{kind}:{name}"
  if key not in secs:
    return None
  s = secs[key]
  out = collections.OrderedDict()
  inh = s.get("inherits")
  if inh:
    for p in [x.strip() for x in inh.split(";") if x.strip()]:
      r = resolve(p, kind)
      if r is None:
        print("MISSING parent", p, file=sys.stderr)
        continue
      out.update(r)
  out.update(s)
  return out


if __name__ == "__main__":
  kind = sys.argv[2]
  keys = sys.argv[4:] if len(sys.argv) > 4 else None
  r = resolve(sys.argv[3], kind)
  if r is None:
    print("not found")
    sys.exit(1)
  for k, v in r.items():
    if keys is None or k in keys:
      print(f"{k} = {v[:200]}")
