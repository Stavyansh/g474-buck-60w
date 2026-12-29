#!/bin/sh
# Makes the order files for the current board in fab/rev1. Sends nothing anywhere.
# The connection check needs: pip install gerbonara cairosvg scipy numpy pillow  (PYTHON=path/to/venv/python)
set -e
cd "$(dirname "$0")/.."
N=g474-buck-60w-mini; O=fab/rev1; T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
kicad-cli pcb drc --exit-code-violations --schematic-parity --severity-all -o "$T/drc.rpt" $N.kicad_pcb >/dev/null || { cat "$T/drc.rpt"; exit 1; }
rm -rf $O/gerber; mkdir -p $O/gerber
kicad-cli pcb export gerbers --layers F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts --no-protel-ext --subtract-soldermask --check-zones -o $O/gerber/ $N.kicad_pcb >/dev/null
kicad-cli pcb export drill --format excellon --excellon-separate-th --excellon-units mm --generate-map --map-format gerberx2 -o $O/gerber/ $N.kicad_pcb >/dev/null
kicad-cli pcb export pos --format csv --units mm --side front --exclude-dnp -o $O/positions-top.csv $N.kicad_pcb >/dev/null
kicad-cli pcb export pos --format csv --units mm --side back --exclude-dnp -o $O/positions-bottom.csv $N.kicad_pcb >/dev/null
kicad-cli sch export bom --fields 'Reference,Value,Footprint,MPN,element14' --group-by 'Value,Footprint,MPN' -o "$T/bom.csv" $N.kicad_sch >/dev/null
python3 fab/tools/order_list.py "$T/bom.csv" $O/order-list.csv
kicad-cli sch export netlist --format kicadxml -o "$T/n.xml" $N.kicad_sch >/dev/null
/usr/bin/python3 - $N.kicad_pcb > "$T/pads.txt" <<'PY'
import sys, pcbnew
for f in pcbnew.LoadBoard(sys.argv[1]).GetFootprints():
    for p in f.Pads():
        if p.GetNumber(): q = p.GetPosition(); print(f.GetReference(), p.GetNumber(), q.x / 1e6, -q.y / 1e6, 3 if f.IsFlipped() else 0)
PY
"${PYTHON:-python3}" fab/tools/check_gerbers.py $O/gerber "$T/n.xml" "$T/pads.txt"
python3 - $O $N <<'PY'
import sys, zipfile, glob, os
o, n = sys.argv[1:]
with zipfile.ZipFile(f'{o}/{n}-rev1-gerbers.zip', 'w', zipfile.ZIP_DEFLATED) as z:
    for f in sorted(glob.glob(f'{o}/gerber/*')) + [f'{o}/fab-notes.txt']: z.write(f, os.path.basename(f))
    print(z.filename, len(z.namelist()), 'files')
PY
