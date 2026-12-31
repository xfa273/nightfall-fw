#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
mkdir -p build/hil_host
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -O1 -g -DSTM32F413xx \
  -fsanitize=address,undefined -fno-omit-frame-pointer \
  -Iboard/f413 -Invm -Itools/hil/nvm_stubs -Iplatform/trace \
  -Iplatform/stm32f413/HM_Nightfall_f413_preorder/Core/Inc \
  -Iplatform/stm32f405/Core/Inc -Iparams/f413_preorder \
  tools/hil/f413_strobe_tests.c -o build/hil_host/f413_strobe_tests
ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1 \
  build/hil_host/f413_strobe_tests
