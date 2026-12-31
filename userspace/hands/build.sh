#!/bin/sh
# out/Hands.app: the hand program with ONNX Runtime and the models, for `./puck.sh install`. Tests on the Mac first. The models hold Meta's
# weights: out/ is not in Git, and the app is not to be passed on.
set -eu
cd "$(dirname "$0")"
WHAT=${1:-}
Q=${HANDS_SOURCE:-$HOME/workspace/monado-aura/src/xrt/tracking/hand/quest3/ume}
M=${HANDS_MODELS:-$HOME/.local/share/monado/hand-tracking-models/quest3}
R=../../out/onnxruntime/build-xros/libonnxruntime.1.32.0.dylib I=../../out/onnxruntime/src/include/onnxruntime/core/session
B=$(brew --prefix onnxruntime)          # for the test on the Mac
[ -f $R ] || ./runtime.sh
rm -rf out/ume; mkdir -p out; cp -R "$Q" out/ume; Q=$PWD/out/ume      # the tracker's checkout stays as it is
for p in patches/*.patch; do patch -s -d out/ume -p1 < $p; done
for l in $R $B/lib/libonnxruntime.dylib; do
  if strings -a "$l" | grep -q 'telemetry_1ds\|ORT_DISABLE_TELEMETRY'; then echo "$l has Microsoft's telemetry in it: not using it" >&2; exit 1; fi
done
[ "$WHAT" = madeup ] && [ -x out/Hands.app/puck_hands ] && [ -f out/Hands.app/models/hand_model.json ] && rm -rf out/keep && mv out/Hands.app out/keep
rm -rf out/mac out/xros out/Hands.app; A=out/Hands.app; mkdir -p out/mac out/xros $A/Frameworks $A/models
T="backends/ort_session backends/split_net backends/ncnn_net backends/mediapipe/hand_fusion backends/mediapipe/mp_hands backends/mediapipe/meta_det
   backends/mediapipe/mediapipe_backend backends/umetrack/ume_geometry backends/umetrack/microgestures backends/umetrack/umetrack_backend
   common/config common/json"
compile() {     # FOLDER COMPILER...
  o=$1; shift; jobs=
  for f in $T; do "$@" -std=c++20 -O2 -w -I$Q/src -I$Q/include -I$I -c $Q/src/$f.cpp -o $o/$(basename $f).o & jobs="$jobs $!"; done
  for f in hands_quest3.cpp ../slam/slam_defaults.cpp; do "$@" -std=c++20 -O2 -Wall -Wextra -Werror -I$Q/src -I$Q/include -c $f -o $o/$(basename $f .cpp).o & jobs="$jobs $!"; done
  for j in $jobs; do wait $j; done
}
compile out/mac clang++
clang++ -std=c++20 -O2 -Wall -Wextra -Werror tests/hands_test.cpp out/mac/*.o $B/lib/libonnxruntime.dylib -o out/hands_test
out/hands_test "$M" 2> out/hands_test.log || { tail -5 out/hands_test.log >&2; exit 1; }
L=$A/Frameworks/libonnxruntime.1.dylib
cp $R $L
strip -x $L 2>/dev/null
codesign -f -s - $L 2>/dev/null
program() {     # OUTPUT OBJECTS...: the app's own program
  o=$1; shift
  xcrun --sdk xros clang++ -target arm64-apple-xros26.0 -std=c++20 -O2 -Wall -Wextra -Werror ${RECORD:+-DRECORD} -c main.cpp -o out/main.o
  xcrun --sdk xros swiftc -target arm64-apple-xros26.0 -O -warnings-as-errors -module-name Hands app/main.swift out/main.o "$@" -lc++ -Xlinker -rpath -Xlinker @executable_path/Frameworks -o $o
}
cp app/Info.plist $A/
if [ "$WHAT" = madeup ]; then       # tests/hands_madeup.cpp in place of the model
  xcrun --sdk xros clang++ -target arm64-apple-xros26.0 -std=c++20 -O2 -Wall -Wextra -Werror ${MENU:+-DMENU=$MENU} ${GAZED:+-DGAZED} ${TILT:+-DTILT=$TILT} ${CURL:+-DCURL} ${BEHIND:+-DBEHIND} ${STILL:+-DSTILL} ${KEYS:+-DKEYS=$KEYS} ${DRAW:+-DDRAW -DDRAW_AFTER=$DRAW} -c tests/hands_madeup.cpp -o out/madeup.o
  program $A/puck_hands out/madeup.o
  rm -r $A/Frameworks
  rm -rf out/madeup; mkdir out/madeup; mv $A out/madeup/; [ ! -d out/keep ] || mv out/keep $A; echo "built out/madeup/Hands.app"; exit
fi
compile out/xros xcrun --sdk xros clang++ -target arm64-apple-xros26.0
program $A/puck_hands out/xros/*.o $L
for f in hand_model.json LICENSE.MediaPipe det_v81_int8.onnx fwdpe_1view_int8.onnx fwdpe_2view_int8.onnx fwdpe_scale_int8.onnx palm_detection_lite.onnx hand_landmark_lite.onnx; do cp "$M/$f" $A/models/; done
[ "$WHAT" != survey ] || echo "puck_survey = 1" > $A/models/hands.conf     # survey.h
cp $Q/LICENSE.UmeFrame ../../out/onnxruntime/src/LICENSE $A/
echo "built $A ($(du -sh $A | cut -f1 | tr -d ' '))"
