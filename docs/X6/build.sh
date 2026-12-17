#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
export RTT_EXEC_PATH="$(dirname "$(command -v arm-none-eabi-gcc)")"
px="${PX4_ROOT:-$HOME/PX4-Autopilot}"
io=target/pixhawk/fmt-io/project
args=()
airframe=1
if (( $# > 1 )); then
  if [[ $# != 2 || ! $1 =~ ^droneer(-ecl)?$ || ! $2 =~ ^[1-8]$ ]]; then
    echo "Expected droneer or droneer-ecl followed by airframe 1..8" >&2
    exit 2
  fi
  airframe=$2
fi
case "${1:-}" in
 io-header)
  d=target/droneer/x6
  bash docs/X6/build.sh io-offset
  python3 - "$io/build/fmt_io_droneer_x6.bin" "$d/build/io_image.h" <<'PY'
import pathlib,sys,struct,zlib
b=pathlib.Path(sys.argv[1]).read_bytes()
sp,pc=struct.unpack_from('<II',b)
assert len(b)%4==0 and len(b)<=61440 and 0x08001000<pc<0x08001000+len(b) and pc&1
crc=zlib.crc32(b.ljust(61440,b'\xff'),0xffffffff)^0xffffffff
out=pathlib.Path(sys.argv[2])
out.parent.mkdir(exist_ok=True)
out.write_text('#define IO_CRC 0x%08xU\nstatic const uint8_t image[]={\n'%crc+
               ''.join(','.join(map(str,b[i:i+32]))+',\n' for i in range(0,len(b),32))+'};\n')
PY
  exit 0 ;;
 droneer|droneer-ecl)
  d=target/droneer/x6; board=5801; name=fmt_droneer-x6
  if [[ $airframe != 1 ]]; then name+=-af$airframe; fi
  if [[ "$1" == droneer-ecl ]]; then name+=-ecl; args=(--ins=px4_ecl); fi ;;
 cuav) d=target/cuav/v6x; board=53; proto=px4/fmu-v6x; name=fmt_cuav-v6x ;;
 io-swd|io-offset)
  standalone=0; name=fmt_io_droneer_x6; origin=0x08001000
  if [[ "$1" == io-swd ]]; then standalone=1; name+=_swd_08000000; origin=0x08000000; fi
  FMT_IO_BOARD=droneer_x6 FMT_IO_STANDALONE=$standalone scons -C "$io" -j8
  python3 - "$io/build/$name.bin" "$origin" <<'PY'
import sys,struct,pathlib
p=pathlib.Path(sys.argv[1]); b=p.read_bytes();addr=int(sys.argv[2],0)
sp,pc=struct.unpack_from('<II',b)
assert len(b)+addr<=0x08010000 and 0x20000000<sp<=0x20002000 and addr<pc<addr+len(b) and pc&1
print(p,hex(addr),len(b),'bytes')
PY
  exit 0 ;;
 *) echo "usage: bash docs/X6/build.sh droneer|droneer-ecl|cuav|io-swd|io-offset"; exit 2 ;;
esac
scons -C "$d" -j8 --vehicle=Multicopter --airframe="$airframe" "${args[@]}"
f="$d/build/$name"
tmp=$(mktemp "$f.XXXXXX")
trap 'rm -f "$tmp"' EXIT
if [[ "$board" == 5801 ]]; then
python3 - "$f.bin" >"$tmp" <<'PY'
import base64, json, pathlib, sys, time, zlib
p=pathlib.Path(sys.argv[1])
b=p.read_bytes()
print(json.dumps(dict(board_id=5801, magic='PX4FWv1', description='Droneer X6 FMT',
    image=base64.b64encode(zlib.compress(b,9)).decode(), build_time=int(time.time()),
    summary=p.stem, version='FMT-X6', image_size=len(b), image_maxsize=1966080,
    git_identity='', board_revision=0)))
PY
else
python3 "$px/Tools/px_mkfw.py" --prototype "$px/boards/$proto/firmware.prototype" --image "$f.bin" --version FMT-X6-ground --summary "$name" --description ground-test >"$tmp"
fi
python3 - "$f.bin" "$tmp" "$board" <<'PY'
import sys,json,zlib,base64,struct,pathlib
b=pathlib.Path(sys.argv[1]).read_bytes()
j=json.load(open(sys.argv[2])); sp,pc=struct.unpack_from('<II',b)
assert int(j['board_id'])==int(sys.argv[3]) and len(b)==j['image_size'] and len(b)<=1966080
assert zlib.decompress(base64.b64decode(j['image']))==b
assert pc&1 and 0x08020000<pc<0x08020000+len(b) and 0x24000000<=sp<=0x24080000
print('verified',j['board_id'],len(b))
PY
if [[ $board != 5801 ]]; then f+=-local; fi
mv "$tmp" "$f.px4"
echo "$f.px4"
