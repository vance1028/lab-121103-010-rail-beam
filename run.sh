#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
CXX="${CXX:-clang++-14}"
SRC="src/engine.cpp src/evidence.cpp src/booking.cpp src/bench.cpp src/main.cpp"
mode=${2:-normal}
case "$mode" in normal|boundary) ;; *) echo "bad mode" >&2; exit 2;; esac
case "${1:-}" in
 reference)
   "$CXX" -std=c++17 -O2 -Wall -Wextra -Isrc $SRC -o build/bench
   build/bench reference "samples/reference-$mode.csv"
   ;;
 inputs)
   "$CXX" -std=c++17 -O2 -Wall -Wextra -Isrc $SRC -o build/bench
   build/bench inputs "samples/inputs-$mode.csv"
   ;;
 bench)
   "$CXX" -std=c++17 -O2 -Wall -Wextra -Isrc $SRC -o build/bench
   build/bench bench samples "${3:-2000}" "${4:-0.000625}"
   ;;
 selftest)
   "$CXX" -std=c++17 -O2 -Wall -Wextra -Isrc $SRC -o build/bench
   build/bench selftest
   ;;
 verify)
   "$CXX" -std=c++17 -O2 -Wall -Wextra -Isrc src/engine.cpp src/evidence.cpp src/booking.cpp src/bench.cpp src/verify.cpp -o build/verify
   build/verify
   ;;
 asan)
   # 本容器静态 ASan 运行时存在与被测代码无关的瞬时 SEGV（最小空程序亦可复现）。
   # 对每个用例做有限重试：若为真实内存错误，ASan 会稳定输出 ERROR 且重试仍失败。
   "$CXX" -std=c++17 -g -O1 -fsanitize=address -fno-omit-frame-pointer -Isrc $SRC -o build/bench-asan
   run_asan() {
       bin=$1; shift
       n=0
       while [ $n -lt 5 ]; do
           ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 "$bin" "$@" >/tmp/asan_case.log 2>&1 && return 0
           if grep -q "ERROR: AddressSanitizer" /tmp/asan_case.log; then
               cat /tmp/asan_case.log >&2; return 1   # 真实内存错误，立即失败
           fi
           n=$((n+1))                                   # 环境瞬时 SEGV，重试
       done
       echo "ASan runtime unstable in this environment (transient SEGV, no ASan ERROR)" >&2
       return 1
   }
   for kind in normal boundary; do
     run_asan build/bench-asan reference "samples/reference-$kind.csv"
     run_asan build/bench-asan inputs "samples/inputs-$kind.csv"
   done
   run_asan build/bench-asan bench samples 1000 0.000625
   # 原 fixture 在 ASan 下复跑
   "$CXX" -std=c++17 -g -O1 -fsanitize=address -fno-omit-frame-pointer -fno-pie -no-pie fixture/reference.cpp -o build/reference-asan
   "$CXX" -std=c++17 -g -O1 -fsanitize=address -fno-omit-frame-pointer -fno-pie -no-pie fixture/input.cpp -o build/input-asan
   for kind in normal boundary; do
     run_asan build/reference-asan "samples/reference-$kind.csv"
     run_asan build/input-asan "samples/inputs-$kind.csv"
   done
   echo "ASan all clean"
   ;;
 *) echo 'sh run.sh reference|inputs|bench|selftest|asan [normal|boundary] [N] [dt]' >&2; exit 2;;
esac
