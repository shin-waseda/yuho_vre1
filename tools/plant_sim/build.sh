#!/bin/sh
# plant_sim を PC 向けにビルドする(ファームウェアのビルドではない)。
# ファームウェアの app/ と logic/ のソースをそのままコンパイルし、interface/ だけシミュ用に差し替える。
#   build/plant_sim   CLI
#
# どのファームウェアをコンパイルするか(FW)は、次の順に決める:
#   1. 環境変数 YUHO_FW            例: YUHO_FW=/m/User/STM32CubeIDE/workspace_1.19.0/yuho sh build.sh
#   2. fw_root.local の1行目       (この PC だけの設定。git に入れない)
#   3. このリポジトリ(../..)        (このブランチにコミットされたファームウェア)
# シミュのコードは worktree に置き、ファームウェアは CubeIDE の作業フォルダの最新(コミット前の変更も含む)を
# 使えるようにするため(docs/plant_sim_design.md 記録 7)。
set -e
cd "$(dirname "$0")"

FW="${YUHO_FW:-}"
if [ -z "$FW" ] && [ -f fw_root.local ]; then
    FW=$(head -n 1 fw_root.local | tr -d '\r')
fi
if [ -z "$FW" ]; then
    FW=../..
fi
if [ ! -f "$FW/Core/Inc/params.h" ]; then
    echo "firmware not found: $FW (Core/Inc/params.h がない)" >&2
    exit 1
fi

# どのファームウェアか(ブランチ@コミット、コミット前の変更があれば +dirty)を実行ファイルに埋め込む
FW_ABS=$(cd "$FW" && pwd)
FW_REV=$(git -C "$FW" rev-parse --abbrev-ref HEAD 2>/dev/null || echo "?")@$(git -C "$FW" rev-parse --short HEAD 2>/dev/null || echo "?")
if [ -n "$(git -C "$FW" status --porcelain -- Core 2>/dev/null)" ]; then
    FW_REV="$FW_REV+dirty"
fi
echo "firmware: $FW_ABS ($FW_REV)"

mkdir -p build

# app/test_mode.c は TIM のレジスタを直接読むので除く(TestMode_Run は sim_hw.c に置いた)
# app/mode_ui.c は下で別にコンパイルする
APP=$(ls "$FW"/Core/Src/app/*.c | grep -v '/test_mode\.c$' | grep -v '/mode_ui\.c$')
LOGIC=$(ls "$FW"/Core/Src/logic/*.c "$FW"/Core/Src/logic/*/*.c)
# interface/ は battery.c だけ実機のものを使う(HAL に触らない)
IFACE="$FW/Core/Src/interface/battery.c"
SIM="sim_main.c sim_clock.c sim_hw.c sim_sd.c sim_operator.c sim_ui_hook.c plant.c world.c sensor_model.c ../maze_sim/sim_core.c"

# sim_inc を先に置いて、ファームウェアの "main.h" をシミュ用のものにする
CFLAGS="-std=gnu11 -Wall -Wextra -O2 -Isim_inc -I. -I$FW/Core/Inc"

# mode_ui.c の値を選ぶ関数と手かざしの待ちを *_fw の名前にする。ほかのファイルからの呼び出しは sim_ui_hook.c が受け、
# 何を聞いているかを覚えてから本物を呼ぶ(GUI の下見のため。ファームウェアのソースは変えない。記録 17)
RENAME="-DModeUI_SelectValue=ModeUI_SelectValue_fw -DModeUI_SelectValueFrom=ModeUI_SelectValueFrom_fw"
RENAME="$RENAME -DModeUI_WaitHandStartOrClick=ModeUI_WaitHandStartOrClick_fw -DModeUI_WaitHandStart=ModeUI_WaitHandStart_fw"
gcc $CFLAGS $RENAME -c -o build/mode_ui.o "$FW/Core/Src/app/mode_ui.c"

gcc $CFLAGS -DSIM_FW_DESC="\"$FW_ABS ($FW_REV)\"" -o build/plant_sim $SIM $APP $LOGIC $IFACE build/mode_ui.o -lm
echo "built tools/plant_sim/build/plant_sim"
