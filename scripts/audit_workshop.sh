#!/usr/bin/env bash
# Run from the repository root after cargo build --release.
set -euo pipefail
root=${1:?Pass the PROJ_PRINT directory}
out=${2:?Pass a new directory for the raw reports and print jobs}
mkdir "$out"
mkdir "$out"/{saved,auto,scenes,models,mask-saved,mask-auto}
cli=target/release/anycubicstudio
compare() { python3 scripts/compare_workshop.py "$@"; }

compare inventory test "$root" > "$out/inventory.json"
# The two Bosch _ref scenes and the two copies of 16.11 and V5 match byte for byte.
cmp test/test_compare_ref.pwscene test/test_hollow_ref.pwscene
cmp test/16.11.pwscene "$root/FINAL_PRINT/16.11.pwscene"
cmp test/test1.pwscene "$root/Plasti_Inserts_V5_1_2.pwscene"
for file in "$root"/*.pwscene "$root"/FINAL_PRINT/*.pwscene \
            test/{main_scene_ok,mansupporttest_ref,test_hollow_ref}.pwscene; do
    name=$(basename "$file" .pwscene)
    echo "Measuring $name"
    ANYCUBIC_SUPPORT_DIAGNOSTICS=1 compare scene "$file" > "$out/scenes/$name.json"
    reference="$(dirname "$file")/01_$name.pwsz"
    if [[ ! -f $reference ]]; then
        continue
    fi
    "$cli" workshop-scene-import "$file" "$out/saved/$name.project"
    python3 - "$out" "$name" <<'PY'
from pathlib import Path
import json
import sys
out, name = Path(sys.argv[1]), sys.argv[2]
project = json.loads((out / 'saved' / (name + '.project')).read_bytes())
for obj in project['objects']:
    if obj.get('workshop_supports') != 'saved':
        raise ValueError(f'{name} has no comparable support graph')
    obj['workshop_supports'] = 'regenerate'
(out / 'auto' / (name + '.project')).write_text(json.dumps(project))
for obj in project['objects']:
    # Without the explicit Z placement disabling supports could move the model.
    if abs(obj['transform']['translation_mm'][2]) <= 1e-9:
        raise ValueError(f'{name} has automatic lift, cannot subtract an unlifted model')
    obj['supports'].update(enabled=False, auto_generate=False, manual_points=[])
(out / 'models' / (name + '.project')).write_text(json.dumps(project))
PY
    "$cli" project-slice "$out/models/$name.project" "$out/models/$name.pwsz"
    for mode in saved auto; do
        job="$out/$mode/$name"
        "$cli" project-slice "$job.project" "$job.pwsz"
        compare layers "$reference" "$job.pwsz" "$job.csv" > "$job.json"
        # The tallest raft in the six reference jobs is 0.8 mm.
        compare layers "$reference" "$job.pwsz" "$out/mask-$mode/$name.csv" \
            --exclude-model "$out/models/$name.pwsz" --min-z 0.8 > "$out/mask-$mode/$name.json"
    done
done
compare reports "$out/csv" "$out/inventory.json" "$out"/scenes/*.json \
    --saved "$out/saved" --auto "$out/auto" --support-masks "$out"

# Reproduce the unarchived raft independently of the other 16 parts.
"$cli" workshop-scene-import test/test_first_print.pwscene "$out/first.project"
python3 - "$out" <<'PY'
from pathlib import Path
import json
import sys
out = Path(sys.argv[1])
p = json.loads((out / 'first.project').read_bytes())
i = p['names'].index('Bottom.STEP')
p['names'], p['objects'] = [p['names'][i]], [p['objects'][i]]
(out / 'bottom.project').write_text(json.dumps(p))
PY
for i in 1 2; do
    "$cli" project-object-viewer-scene "$out/bottom.project" 0 "$out/bottom-$i.acv"
done
cmp "$out/bottom-1.acv" "$out/bottom-2.acv"
"$cli" project-slice "$out/bottom.project" "$out/bottom.pwsz"
for i in 0 1 7 15; do
    compare holes "$out/bottom.pwsz" --layer "$i" > "$out/bottom-$i.json"
done
