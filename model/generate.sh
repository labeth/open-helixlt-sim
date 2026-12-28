#!/usr/bin/env bash
# Validate the engineering model and regenerate model/generated/ (AsciiDoc, decisions, views, trace matrix).
# Needs the engineering-model-go CLIs (engdoc, engview, engtrace) of the EMG_COMMIT in .github/workflows/ci.yml on PATH (or in ~/.local/bin).
set -euo pipefail
cd "$(dirname "$0")/.."
PATH="$PATH:$HOME/.local/bin"
# Model workspace: the nearest engmod.work.yml above the checkout (or ENGMOD_WORK) maps the sibling models
# (open-helixlt-sim, open-sharc-toolchain, open-helixlt-sdk) to their checkouts; see the replacements in open-helixlt.work.yml.
out=model/generated
mkdir -p "$out"
# The code root is absolute: with --code-root . the engine (v0.14.2) skips the code coverage checks
# (code.owner_unresolved, code.interface_unlinked, ...), so the gate would pass what it must refuse.
engdoc --model model/engmod.yml --code-root "$PWD" --out "$out/ARCHITECTURE.adoc" --decisions-out "$out/DECISIONS.adoc"
# engview does not resolve model dependencies: render the views from a copy without cross-model and code references
# (ARCHITECTURE.adoc, rendered by engdoc, has the composed views).
tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
cp -R model/*.yml model/health-baseline.json model/cue.mod "$tmp/"
python3 - "$tmp" <<'PY'
import sys, yaml, os, re
d = sys.argv[1]
# YAML 1.2 booleans only: PyYAML's 1.1 rules would read the transition key "on" as true
class Loader(yaml.SafeLoader): pass
Loader.yaml_implicit_resolvers = {k: [r for r in v if r[0] != "tag:yaml.org,2002:bool"]
                                  for k, v in yaml.SafeLoader.yaml_implicit_resolvers.items()}
Loader.add_implicit_resolver("tag:yaml.org,2002:bool", re.compile(r"^(?:true|false)$"), list("tf"))
def load(n): return yaml.load(open(os.path.join(d, n)), Loader=Loader)
def save(n, v): open(os.path.join(d, n), "w").write(yaml.safe_dump(v, sort_keys=False))
m = load("engmod.yml"); m["dependencies"] = []; save("engmod.yml", m)
a = load("architecture.yml"); a["architecture"].pop("composition", None); save("architecture.yml", a)
b = load("behavior.yml")
b["behavior"]["relationships"] = [r for r in b["behavior"]["relationships"] if "::" not in r["to"] + r["from"]]
save("behavior.yml", b)
q = load("requirements.yml")
for r in q["requirements"]: r.pop("sourceRefs", None)
save("requirements.yml", q)
PY
rm -rf "$out/views"
engview --model "$tmp/engmod.yml" --out-dir "$out/views"
# engdoc above is the gate (it composes the dependency models). engtrace v0.14.2 validates without
# the composition, so it refuses the references to the toolchain's published elements (tc::...)
# that engdoc accepts; until the engine is fixed its failure is reported, not fatal.
if ! engtrace --model model/engmod.yml --code-root "$PWD" --out "$out/TRACE-MATRIX.json"; then
  echo "warning: engtrace failed (engine issue: no composition in engtrace); TRACE-MATRIX.json not written" >&2
fi
echo "model OK; generated into $out"
