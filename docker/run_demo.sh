#!/usr/bin/env bash
# Headless VBM replication demo: unit tests, the stock ./vbm program on a
# fixed-seed random map and on a bundled image, the upstream Octave interface,
# then docker/experiments.py.
# Prints "[demo] RESULT: PASS" or "[demo] RESULT: FAIL"; any failing step
# (non-zero exit status of a solver, test or experiment) makes it FAIL.
# Extra args are passed to experiments.py (e.g. --quick).
set -u
cd /vbm
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}
mkdir -p results
status=0
fail() { echo "[demo] FAILED: $*"; status=1; }

# Run the stock ./vbm (VBM, V*, A*, distance function) with the current config.
# ./vbm exits non-zero if any enabled solver fails.
run_vbm() {
  ./vbm > "$1" 2>&1
  local rc=$?
  [ $rc -eq 0 ] || fail "./vbm exited with status $rc (log: $1)"
  grep -A1 "Visibility-based solver output" "$1" | grep -q "Execution time" \
    || fail "no VBM output in $1"
}

echo "[demo] 1/5 ctest (upstream unit tests: visibility cache, diagonal corners)"
ctest --test-dir build --output-on-failure || fail "ctest"

echo "[demo] 2/5 stock ./vbm, random 1000x1000 map with 15 obstacles (fixed seed)"
cp config/settings.config /tmp/settings.orig
# corners (0,0) and (999,999) are never covered by generated obstacles
sed -i 's/^randomSeed=.*/randomSeed=0/; s/^initialFrontline=.*/initialFrontline={0, 0}/; s/^target_x=.*/target_x=999/; s/^target_y=.*/target_y=999/' config/settings.config
run_vbm results/vbm_random.log
sed -n '/Environment output/,$p' results/vbm_random.log | grep -v '^$'

echo "[demo] 3/5 stock ./vbm, bundled image images/lab_image_edited.png (893x646)"
# free start/target cells (config uses a bottom-left origin)
read SX SY TX TY < <(cd docker && python3 -c "
import experiments as E
f = E.load_png('/vbm/images/lab_image_edited.png'); H = f.shape[0]
s, g = E.pick_points(f, 1, seed=7, min_dist=300)
print(s[0], H - 1 - s[1], g[0][0], H - 1 - g[0][1])")
echo "[demo] lab start=($SX,$SY) target=($TX,$TY)"
sed -i "s/^mode=.*/mode=2/; s#^imagePath=.*#imagePath=images/lab_image_edited.png#; s/^initialFrontline=.*/initialFrontline={$SX, $SY}/; s/^target_x=.*/target_x=$TX/; s/^target_y=.*/target_y=$TY/" config/settings.config
run_vbm results/vbm_lab.log
sed -n '/Loaded image/,$p' results/vbm_lab.log | grep -v '^$'
cp output/*.png results/ || fail "no output images from ./vbm"

echo "[demo] 4/5 upstream interface_octave.m on a 300x300 random map (headless, figures -> results/octave_fig*.png)"
cp /tmp/settings.orig config/settings.config
sed -i 's/^randomSeed=.*/randomSeed=0/; s/^ncols=.*/ncols=300/; s/^nrows=.*/nrows=300/; s/^minWidth=.*/minWidth=20/; s/^maxWidth=.*/maxWidth=50/; s/^minHeight=.*/minHeight=20/; s/^maxHeight=.*/maxHeight=50/; s/^initialFrontline=.*/initialFrontline={0,0}/; s/^target_x=.*/target_x=299/; s/^target_y=.*/target_y=299/' config/settings.config
# Octave's textscan needs a config without comments/blank lines/spaces in initialFrontline
sed -i -e '/^#/d' -e '/^ *$/d' -e 's/ *#.*//' -e 's/^initialFrontline={\([0-9]*\), *\([0-9]*\)}/initialFrontline={\1,\2}/' config/settings.config
# interface_octave.m ignores the exit status of its system('./vbm') call; the
# shim docker/octave_headless/system.m turns a non-zero status into an error.
# The same config is also run with ./vbm directly.
run_vbm results/vbm_octave_config.log
timeout 1200 octave-cli --norc docker/octave_headless/run_interface.m > results/octave_interface.log 2>&1
rc=$?
grep -E "^\[octave\]|error" results/octave_interface.log
[ $rc -eq 0 ] || fail "octave interface exited with status $rc (log: results/octave_interface.log)"
grep -qxF "[octave] ./vbm exit status 0" results/octave_interface.log || fail "no successful ./vbm call inside Octave"
grep -q "interface_octave.m finished" results/octave_interface.log || fail "interface_octave.m did not finish"
cp /tmp/settings.orig config/settings.config

echo "[demo] 5/5 experiments (exactness, Anya-style ground truth, MSFM, scaling)"
python3 docker/experiments.py --out results "$@" || fail "experiments (see the checks above)"

echo "[demo] host loadavg: $(cat /proc/loadavg)"
if [ $status -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $status
