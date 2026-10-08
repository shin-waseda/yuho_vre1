#!/bin/sh
# plant_sim を PC 向けにビルドする(ファームウェアのビルドではない)。
# ファームウェアの app/ と logic/ のソースをそのままコンパイルし、interface/ だけシミュ用に差し替える。
#   build/plant_sim   CLI
set -e
cd "$(dirname "$0")"
ROOT=../..
mkdir -p build

# app/test_mode.c は TIM のレジスタを直接読むので除く(TestMode_Run は sim_hw.c に置いた)
APP=$(ls $ROOT/Core/Src/app/*.c | grep -v '/test_mode\.c$')
LOGIC="$ROOT/Core/Src/logic/*.c $ROOT/Core/Src/logic/*/*.c"
# interface/ は battery.c だけ実機のものを使う(HAL に触らない)
IFACE="$ROOT/Core/Src/interface/battery.c"
SIM="sim_main.c sim_clock.c sim_hw.c plant.c"

# sim_inc を先に置いて、ファームウェアの "main.h" をシミュ用のものにする
CFLAGS="-std=gnu11 -Wall -Wextra -O2 -Isim_inc -I. -I$ROOT/Core/Inc"

gcc $CFLAGS -o build/plant_sim $SIM $APP $LOGIC $IFACE -lm
echo "built tools/plant_sim/build/plant_sim"
