# yuho のソフトウェア解説

マイクロマウス yuho(STM32F405RGT6)のファームウェアを，層(interface・logic・app)ごとに解説します．
それぞれの機能について，ファイルの場所，実装(コード)，変数の置き場所，ほかの層とのつながりを書きます．
制御の方法と，割り込み・メイン・SD などの周期(時間の決まり方)は，章を分けて詳しく書きます．

- 対象のコード: ブランチ `master`，コミット `34f1d1c`(2026-10-11 の東北地区大会で走らせたコード `832f354` に，TEST の LED_ALL_ON を足したもの)．
  行番号(`ファイル:行`)はこのコミットのものです．コードが変わるとずれます．
- 「(計算)」と書いた数字は式や `params.h` の値から求めたもので，実機で測った値ではありません．
  計算は，ファームウェアの logic 層のソースを PC の gcc でコンパイルして求めました．
- 「(未確認)」は，実機やデータシートで確かめていないことです．
- シミュレータ(maze_sim，plant_sim，turn_sim)は別の記事 [simulator_article.md](simulator_article.md) にあります．
- 経緯や調整の記録は `development_log.md`，モデルの解説は [plant_model.md](plant_model.md)，
  モードの操作は [mode_select.md](mode_select.md) と [mode_tree.md](mode_tree.md) にあります．

---

## 目次

1. 全体像
2. 起動から走り出すまで(`main.c`)
3. 周期と時間
4. interface 層(ハードに触る層)
5. logic 層(計算の層)
6. app 層(手順と状態の層)
7. 制御の解説
8. 層のつながり
9. 1回の探索を追う
10. ログ
11. 変数の置き場所
12. `params.h` の値
13. 付録

---

## 1. 全体像

### 1.1 機体とマイコン

| 項目 | 内容 | ソフトでの扱い |
|---|---|---|
| マイコン | STM32F405RGT6(Cortex-M4F，168MHz，flash 1MB，SRAM 128KB + CCMRAM 64KB) | `yuho.ioc` から CubeMX でコードを作る |
| クロック | 内部の HSI 16MHz → PLL で 168MHz | `main.c` の `SystemClock_Config` |
| モーター | FAULHABER(左右1つずつ．前後の車輪をギアで回す) | TIM2 の PWM，向きのピン，STBY |
| エンコーダ | IEH2-4096(モーターの軸．A/B 相) | TIM4(左)・TIM8(右)のエンコーダモード(4逓倍) |
| ギア | 13:42 | `params.h` の `GEAR_PINION_T`，`GEAR_SPUR_T` |
| タイヤ | ノギスで φ23.35mm，走りに合わせた実効値 23.81mm | `WHEEL_DIAMETER_MM` |
| トレッド | ジャイロに合わせた実効値 64.75mm | `TREAD_WIDTH_MM` |
| ジャイロ | ICM-42688-P(SPI2，±2000dps) | `interface/gyro.c` |
| 壁センサー | 赤外線の発光部4つと受光部4つ(L，FL，FR，R) | ADC1 と発光のピン(`interface/sensor.c`) |
| 電池 | 2S LiPo．33kΩ / 20kΩ で分圧して PC0 へ | ADC1 の5つ目(`interface/battery.c`) |
| 記録 | microSD(SDIO 4bit + DMA2 + FatFs) | `interface/sdcard.c` |
| 通信 | USART1(115200bps) | `printf` と，ログの送信 |
| 表示 | マイコン直結の LED 6個 + 74HC595 ×2 の LED 16個 | `interface/led.c` |
| 入力 | ボタン1つ(PA6)，右タイヤを回す(モードを選ぶ)，FL のセンサーに手をかざす(走り出す) | `interface/button.c`，`app/mode_ui.c` |
| ファン・ブザー | TIM3 の CH1・CH2 | 初期化だけで，ソフトでは使っていない |

ピンの割り当ては `Core/Inc/main.h`(CubeMX が作る)にあります．主なものは次のとおりです．

| 名前 | ピン | 用途 |
|---|---|---|
| `Sensor_L` / `Sensor_FR` / `Sensor_R` / `Sensor_FL` | PA0 / PA1 / PA2 / PA3 | 壁センサーの受光(ADC1 の CH0〜CH3) |
| `Vol_Check` | PC0 | 電池の電圧(ADC1 の CH10) |
| `IR_L` / `IR_FR` / `IR_FL` / `IR_R` | PH1 / PH0 / PC14 / PC15 | 壁センサーの発光 |
| `Motor_L_PWM` / `Motor_R_PWM` | PA5 / PB11 | TIM2 の CH1 / CH4 |
| `Motor_L_CW` / `Motor_L_CCW` | PC5 / PC4 | 左のモーターの向き |
| `Motor_R_CW` / `Motor_R_CCW` | PB1 / PB10 | 右のモーターの向き |
| `Motor_STBY` | PB0 | モータードライバを有効にする |
| `ENC_L_A` / `ENC_L_B` | PB6 / PB7 | TIM4 |
| `ENC_R_A` / `ENC_R_B` | PC6 / PC7 | TIM8 |
| `CS`，`SCLK` / `MISO` / `MOSI` | PA4，PB13 / PB14 / PB15 | ジャイロ(SPI2) |
| `SD_DAT0〜3`，`SD_CLK`，`SD_CMD` | PC8〜PC11，PC12，PD2 | SD カード(SDIO) |
| `UART_TX` / `UART_RX` | PA9 / PA10 | USART1 |
| `LED_1`〜`LED_6` | PC1，PC2，PC3，PC13，PA11，PB12 | 直結の LED |
| `SER_595` / `SCLK_595` / `Latch_595` | PA15 / PA8 / PA7 | シフトレジスタ |
| `Push_IN_1` | PA6 | ボタン |

### 1.2 フォルダとファイル

```
yuho/
├── Core/
│   ├── Inc/                      ヘッダ
│   │   ├── main.h, adc.h, tim.h …   CubeMX が作る(ピンの名前，ハンドルの宣言)
│   │   ├── global.h              全部の層で使う共通の宣言(壁センサーの値)
│   │   ├── params.h              数値(ゲイン・寸法・しきい値・速さの表など)．式は置かない
│   │   ├── interface/            ハードに触る層のヘッダ
│   │   ├── logic/                計算の層のヘッダ(control/，maze/，state_estimation/)
│   │   └── app/                  手順と状態の層のヘッダ
│   ├── Src/
│   │   ├── main.c                起動の順番(CubeMX が作り，USER CODE の中だけ書き足す)
│   │   ├── adc.c, tim.c, spi.c, sdio.c, usart.c, gpio.c, dma.c   CubeMX が作る初期化
│   │   ├── stm32f4xx_it.c        割り込みの入口(CubeMX が作る．HardFault だけ書き足した)
│   │   ├── interface/            ハードに触る層
│   │   ├── logic/                計算の層
│   │   └── app/                  手順と状態の層
│   └── Startup/startup_stm32f405rgtx.s
├── Drivers/                      HAL と CMSIS(ST のもの)
├── FATFS/                        FatFs の設定(App/fatfs.c，Target/ffconf.h，bsp_driver_sd.c，sd_diskio.c)
├── Middlewares/                  FatFs の本体
├── STM32F405RGTX_FLASH.ld        リンカスクリプト(flash を 896KB に縮めてある)
├── yuho.ioc                      CubeMX の設定(ユーザーが CubeIDE で編集する)
├── Debug/                        ビルドの出力(yuho.bin，yuho.elf だけ git に入れる)
├── tools/                        PC のツール(ログ，シミュレータ，MATLAB)
├── docs/                         解説の文書
├── development_log.md など        開発記録(設計・経過・調整の手順・日記)，architecture_discussion.md(層の議論)，divergens.md(元にした機体のコード)
└── logs/                         走らせたログ(git に入れない)
```

ファームウェアのソースの行数(コメントと空行を含む．コミット `34f1d1c`)は，`.c` だけで interface 層 約 1,070 行，
logic 層 約 2,050 行，app 層 約 5,260 行です(ヘッダを含めると 約 1,390，3,090，6,050 行)．CubeMX が作ったファイルは除きます．
app 層のうち 1,919 行は探索と最短走行の `app/search_run.c` です．

### 1.3 3つの層

ファームウェアは，CubeMX が作るコードの上に，3つの層を重ねています(`development_log.md` 3.1，`architecture_discussion.md`)．

```
                 ┌──────────────────────── app/ ────────────────────────┐
                 │ 手順と状態．logic と interface をつなぐ                 │
                 │ mode_ui  search_run  control_loop  logger  failsafe …  │
                 └───────────┬─────────────────────────────┬──────────────┘
                             │ 呼ぶ                          │ 呼ぶ
           ┌─────────────────▼──────────┐       ┌──────────▼─────────────────┐
           │ logic/                      │       │ interface/                  │
           │ 計算．入力 → 出力の関数      │       │ ハードに触る．HAL を呼ぶ     │
           │ HAL もグローバル変数も使わない│       │ encoder motor gyro sensor … │
           └─────────────────┬──────────┘       └──────────┬─────────────────┘
                             │ 読む                          │ 呼ぶ
                 params.h(数値) global.h(共通の宣言)     CubeMX が作るコード(HAL，tim.c，adc.c …)
```

| 層 | 置く物 | してよいこと | してはいけないこと |
|---|---|---|---|
| interface | ハードを動かす薄い関数(エンコーダ，モーター，ジャイロ，壁センサー，LED，SD，flash …) | HAL・CMSIS を呼ぶ | logic・app を呼ぶ(例外は 1 つ．下を見る) |
| logic | 副作用のない計算(PID，台形，壁の制御，スラロームの形，迷路の判断，最短経路) | `params.h` と `global.h` を読む．引数で受け取った構造体を書く | HAL を呼ぶ．interface を include する |
| app | 手順・状態遷移・ログ(探索の流れ，制御の1周期，モード選択) | logic と interface の両方を使う | — |

決まりの根拠は「**副作用があるか**」です．副作用のない計算はすべて logic に寄せます．
そうすると，同じ C のソースを PC でコンパイルしてシミュレーションできます(実際に `tools/maze_sim` と plant_sim がそうしています)．

- **logic は interface を include しない**: logic のファイルが include するのは `global.h`，`params.h`，logic の中のヘッダと C の標準ヘッダだけです(コミット `34f1d1c` で grep して確かめた)．
- **interface は logic・app を include しない**: 例外は `interface/timer.c` の1つだけです．HAL が名前を決めている割り込みのコールバック `HAL_TIM_PeriodElapsedCallback` をここに置き，中身は書かずに app の関数を呼びます．
- **CubeMX が作ったファイルは `USER CODE BEGIN/END` の中だけを書く**: `main.c`(起動の順番)と `stm32f4xx_it.c`(HardFault)にだけ書き足しています．生成し直すと，それ以外は消えるためです．
- **`params.h` は数値だけ**: ゲイン・寸法・しきい値・選べる速さの表を置きます．式は logic に置きます．値を変えた理由も `params.h` のコメントに積み重ねています．
- **`global.h` は共通の宣言だけ**: 壁センサーの値 `ad_r`，`ad_fr`，`ad_fl`，`ad_l` と電池の生の値 `vabt` の `extern` 宣言です．HAL の型に頼らないので，どの層からも読めます．

### 1.4 2つの流れ: 割り込みとメイン

ファームウェアの中では，2つの流れが同時に動いています．

```
時間 ──────────────────────────────────────────────────────────────────►

TIM6 割り込み  ┃■■■□□□□□□□┃■■■□□□□□□□┃■■■□□□□□□□┃■■■□□□□□□□┃   1ms ごと(優先度 0)
(1kHz)          センサー → 制御 → 記録

メイン          ─────目標を渡す──待つ──SD へ流す──壁を読む──経路を計算する──待つ───
(while / 各モード)   (割り込みの合間に動く．割り込みに追い越される)
```

| 流れ | 入口 | すること | 周期 |
|---|---|---|---|
| 割り込み | `interface/timer.c` の `HAL_TIM_PeriodElapsedCallback` | 壁センサーと電池を読む → 制御を1周期進めて PWM を出す → ログの1行を写す | 1ms(TIM6) |
| メイン | `main()` → `ModeUI_Run()` → 各モードの関数 | モードを選ぶ，目標(直進・旋回)を割り込みに渡す，終わるのを待つ，壁を読んで次の動きを決める，ログを SD へ送る | 決まった周期はない(待ちのループ) |

メインは割り込みの合間に動き，割り込みはいつでもメインを追い越します．
そのため，**制御はメインが何をしていても 1ms ごとに必ず動きます**．
重い計算(境界での経路の計算など)や待たされる処理(SD への書き込み)はメインで行い，割り込みの中では待ちません．
2つの流れが同じ変数を触るときの決まりは 8.2 に書きます．

---

## 2. 起動から走り出すまで(`main.c`)

`Core/Src/main.c` の `main()` は CubeMX が作った関数です．`USER CODE BEGIN/END` の中に次の順番を書いています．

```c
int main(void)
{
  HAL_Init();
  /* USER CODE BEGIN Init */
  FaultDiag_ReadAtBoot(); // リセットの原因と、前回の HardFault の記録を読む(表示は UART の初期化の後)
  /* USER CODE END Init */
  SystemClock_Config();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_FATFS_Init();
  /* USER CODE BEGIN 2 */
  setbuf(stdout, NULL);
  printf("Hello, World!\r\n");
  FaultDiag_Print(); // HardFault の後に起動したなら、LED の点滅(約2秒)でも知らせる
  HAL_Delay(100);

  ICM_Init();
  ...
  ICM_CalibrateBlocking(1000);
  ...
  Motor_Init();
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);  // ENC_L
  HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);  // ENC_R
  App_ControlLoop_Init(); // 制御ループは無効状態で起動する。各モード内でApp_ControlLoop_SetEnabled(true)する
  float vbat = Battery_MeasureVoltageBlocking(16);
  ...
  ModeUI_ShowBattery(vbat, 1500);
  if (SDCard_Mount()) { ... }
  RobotMode mode = ModeUI_Select();
  Encoder_SyncDelta();
  HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  ModeUI_Run(mode); // 今あるモードはどれも戻らない
  while (1)
  {
    if (FailSafe_IsTripped()) FailSafe_Halt();
  }
}
```

| 順 | 処理 | 場所 | 中身・理由 |
|---|---|---|---|
| 1 | `HAL_Init` | HAL | SysTick を 1ms にする(`HAL_GetTick` の元．優先度 15) |
| 2 | `FaultDiag_ReadAtBoot` | `interface/fault_diag.c` | リセットの原因(`RCC->CSR`)と，前回の HardFault の記録(CCMRAM)を読む．クロックを変える前に読む |
| 3 | `SystemClock_Config` | `main.c` | HSI 16MHz → PLL(M 16，N 336，P 2，Q 7)で 168MHz．flash の待ちは 5 |
| 4 | `MX_*_Init` | CubeMX のファイル | GPIO(全部の出力を Low で始める)，DMA，ADC1，SPI2，TIM2/3/4/8，USART1，TIM6，FatFs のドライバの登録．SDIO の設定(`MX_SDIO_SD_Init`)はここでは呼ばない(`.ioc` で「関数を呼ばない」にしてあり，`SDCard_Mount` が呼ぶ) |
| 5 | `setbuf(stdout, NULL)` | — | `printf` を貯めずにすぐ送る．1文字ずつ `__io_putchar` → `HAL_UART_Transmit`(待つ) |
| 6 | `FaultDiag_Print` | `interface/fault_diag.c` | リセットの原因を出す．前に HardFault があれば，その場所と LED の速い点滅(約2秒) |
| 7 | `ICM_Init`，`ICM_CalibrateBlocking(1000)` | `interface/gyro.c` | ジャイロを ±2000dps にし，止めたまま 1000 回読んでゼロ点を求める．読む間は `HAL_Delay(1)`(1〜2ms 待つ)なので，全部で 1〜2 秒(`main.c` のコメントでは約 1.1 秒．13.3)．この間は機体を動かさない |
| 8 | `Motor_Init` | `interface/motor.c` | TIM2 の PWM を始める．STBY は Low のまま(ドライバは止めたまま) |
| 9 | `HAL_TIM_Encoder_Start` | HAL | TIM4・TIM8 を数え始める |
| 10 | `App_ControlLoop_Init` | `app/control_loop.c` | オドメトリ・車輪速度の PID・フェイルセーフを初期化し，7 のゼロ点を写す．制御は無効のまま |
| 11 | `Battery_MeasureVoltageBlocking(16)` と `ModeUI_ShowBattery` | `interface/battery.c`，`app/mode_ui.c` | ADC を直接 16 回読んで平均．LED の棒グラフで 1.5 秒出す．ここではフェイルセーフにしない(USB で先に電源が入ると低く出るため) |
| 12 | `SDCard_Mount` | `interface/sdcard.c` | SDIO を設定してマウント．失敗しても止まらない(ログが SD に残らないだけ) |
| 13 | `ModeUI_Select` | `app/mode_ui.c` | 右タイヤを回してモードを選び，ボタンで決める |
| 14 | `Encoder_SyncDelta`，`HAL_TIM_Base_Start_IT(&htim6)` | `interface/encoder.c`，HAL | 選ぶ間に回した分を捨ててから，1ms の割り込みを始める．ここから制御の割り込みが動く |
| 15 | `ModeUI_Run(mode)` | `app/mode_ui.c` | 選んだモードの関数を呼ぶ．どのモードも戻らない(電源を切るまで) |

**なぜモード選択が割り込みより前か**: 割り込みの中の `App_ControlTick` は毎回 `Encoder_GetDeltaR()` を呼び，前回からの差を「持っていく」ので，同じ関数をメインで使うと差を取り合います．
今のモード選択は，カウンタの値を直接読む `Encoder_GetCountR()` を使うので，割り込みが動いていても選べます(各モードの中で速さを選ぶときがそうです．6.4)．

**なぜ `Encoder_SyncDelta` を挟むか**: 選ぶ間に右タイヤを何周も回しています．そのまま割り込みを始めると，最初の 1ms にその差が一度に入り，速さとオドメトリの向きが跳びます．

---

## 3. 周期と時間

この章では，「何が・どれだけの周期で・どの順で」動くかをまとめます．制御の中身は 7 章に書きます．

### 3.1 クロックとタイマー

| 対象 | 元のクロック | 設定(`yuho.ioc` → `*.c`) | 結果 |
|---|---|---|---|
| CPU(SYSCLK・HCLK) | HSI 16MHz → PLL | M 16，N 336，P 2 | 168MHz |
| APB1 | HCLK ÷ 4 | — | 42MHz．APB1 のタイマーは ×2 の 84MHz |
| APB2 | HCLK ÷ 2 | — | 84MHz．APB2 のタイマーは 168MHz |
| PLL48CLK | PLL ÷ Q(7) | — | 48MHz(SDIO の元) |
| **TIM6**(APB1) | 84MHz | プリスケーラ 84−1，周期 1000−1 | **1MHz で数え(1 カウント = 1µs)，1kHz で割り込み** |
| TIM2(APB1) | 84MHz | プリスケーラ 0，周期 4199，PWM モード 1 | **PWM 20kHz**，duty は 0〜4199 の 4200 段 |
| TIM3(APB1) | 84MHz | プリスケーラ 0，周期 4199 | 20kHz(ファン・ブザー．使っていない) |
| TIM4(APB1)・TIM8(APB2) | エンコーダの A/B | エンコーダモード TI12，フィルタ 0，16bit | 両方の相の両方の縁で数える(4逓倍)．数えるだけで割り込みはない |
| ADC1 | PCLK2 ÷ 4 = 21MHz | 12bit，取り込み 28 サイクル，スキャン + 不連続(1つずつ) | 1回の変換 (28 + 12) サイクル ≒ 1.9µs(計算) |
| SPI2(APB1) | 42MHz | ÷2，モード 0，8bit，MSB から | 21MHz(計算) |
| SDIO | PLL48CLK 48MHz | ClockDiv 4，4bit(初期化の後) | 48 ÷ (4 + 2) = 8MHz(計算．データの線は 4 本) |
| USART1 | — | 115200bps，8bit | 約 11.5kB/s(計算) |
| SysTick | HCLK | 1kHz | `HAL_GetTick`，`HAL_Delay` の元 |

`params.h` の `CONTROL_DT_S`(0.001)は，この TIM6 の周期と同じ値を手で書いたものです(TIM6 の設定を変えたら，ここも変える)．

### 3.2 割り込みの優先度

| 割り込み | 優先度(0 が一番高い) | 設定の場所 | 中身 |
|---|---|---|---|
| TIM6(`TIM6_DAC_IRQn`) | **0** | `tim.c` の `HAL_TIM_Base_MspInit` | 制御(`HAL_TIM_IRQHandler` → `HAL_TIM_PeriodElapsedCallback`) |
| SDIO | 5 | `sdio.c` | SD の転送の終わり・エラー |
| DMA2 Stream3 / Stream6 | 6 | `dma.c` | SD の読み / 書きの DMA |
| SysTick | 15(`TICK_INT_PRIORITY`) | `stm32f4xx_hal_conf.h` | `HAL_IncTick` |

- 制御の割り込みが一番高いので，SD の DMA や SDIO の割り込みで制御が遅れることはありません．逆に，制御の割り込みは SD の割り込みを待たせます．
- SysTick は一番低いので，制御の割り込みの中では `HAL_GetTick` が進みません．割り込みの中では `HAL_Delay` を使わず，TIM6 のカウンタ(1µs)で待ちます(4.2)．

### 3.3 1ms の割り込みの中身

`Core/Src/interface/timer.c`:

```c
// TIM6周期割り込み(1kHz)。中身は書かず、appの関数を呼ぶだけに留める。
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance != TIM6) return;

  Sensor_ReadAll();
  App_ControlTick();
  Logger_Sample(); // このtickで確定した値を記録する
}
```

| 順 | 関数 | 層 | すること | かかる時間(見積もり) |
|---|---|---|---|---|
| 1 | `Sensor_ReadAll` | interface | 発光を1つずつ点けて壁センサー4つを読み，電池も読む | 光の安定待ち 50µs × 5 回 = 250µs + ADC の変換 10 回(1回 数µs) |
| 2 | `App_ControlTick` | app | エンコーダとジャイロを読む → 目標を1歩進める → 外側・内側のループ → PWM を出す | ジャイロの SPI(7 バイト) + 浮動小数点の計算 |
| 3 | `Logger_Sample` | app | 記録中なら，登録した列の値を1行写す(間引きあり) | 列の数(最大 40)だけ値を写す |

**合計はおよそ 0.3〜0.4ms と見積もっています(未確認．測っていない)**．光の安定待ちの 250µs が大部分を占めます．
残りの約 0.6ms が，1ms のうちメインが使える時間です．

**順番の意味**:

- センサーを読んでから制御するので，制御は「この tick の」壁センサーの値を使います．
- 制御の後に記録するので，ログの1行は「その tick の入力・目標・出力」がそろった状態になります．
- モーターへの指令(`Motor_Drive`)は割り込みの終わりに出るので，次の割り込みで書き換わるまでの約 1ms の間，同じ duty が出続けます．

**TIM6 のカウンタとの関係**: `Sensor_ReadAll` の中の待ち `tim6_wait_us` は TIM6 のカウンタ(0〜999 を回る)の差で時間を測ります．
カウンタが 999 → 0 に戻る所をまたぐと待ちが短くなる作りですが，`Sensor_ReadAll` は割り込みの始め(カウンタが 0 に戻った直後)に呼ばれ，待ちの合計は約 250µs なので，またぎません．
この関数を割り込みの外や，割り込みの後ろの方で呼ぶと，この前提が崩れます．

### 3.4 測る値の細かさ

| 値 | 測り方 | 1 周期(1ms)あたりの細かさ(計算) |
|---|---|---|
| 車輪の速さ | エンコーダの 1ms の差 × `MM_PER_PULSE` / 0.001 | タイヤ1回転 52,933 パルス．1 パルス = 0.001413mm．速さの細かさは **1.41mm/s** |
| 車輪の距離 | 速さを足し込む | 0.0014mm |
| 角速度 | ジャイロの Z を 1ms ごとに読む(±2000dps，16.4 LSB/dps) | 0.061dps |
| 向き | 角速度を足し込む(0.001 秒をかける) | — |
| 壁センサー | 点灯 − 消灯の差(12bit) | 1 |
| 電池 | 12bit × 3.3V / 4095 × 53/20 | 約 2.1mV．さらに IIR(時定数 約 9.5ms)でならす |

1.5m/s で走っても，1ms の差は約 1,060 パルスです．16bit の差(±32,767)には十分収まります．

### 3.5 メインの待ち方

メインは，ほとんどの時間を「何かを待つループ」の中で過ごします．待ち方で反応の速さが変わります．

| 待ち | 場所 | ループの中 | 反応の細かさ |
|---|---|---|---|
| 目標の距離が届くまで(`WaitTargetDistance`) | `app/search_run.c:184` | フェイルセーフを見る・ログを SD へ流す．**`HAL_Delay` しない** | 割り込みが目標の距離を書いた直後(1ms の刻み) |
| 動きが終わるまで(`WaitMotionDone`) | `app/search_run.c:252` | 同じ + `HAL_Delay(1)` | 1〜2ms |
| 決めた時間だけ(`DelayWatching`) | `app/search_run.c:263` | 同じ + `HAL_Delay(1)` | 1〜2ms |
| モード・値を選ぶ(`SelectIndex`) | `app/mode_ui.c:280` | ボタンとエンコーダを見る + `HAL_Delay(10)` | 10ms |
| 手かざし(`ModeUI_WaitHandStart*`) | `app/mode_ui.c:168`，`194` | FL の値を見る + `HAL_Delay(1)` | 1〜2ms |

**区画の境界を「距離」で待つときは `HAL_Delay` を使いません**．500mm/s で 1ms は 0.5mm なので，遅れると壁を読む位置や曲がり始める位置がずれるためです．
距離の目標は割り込みが 1ms ごとに進めるので，結局 1ms の刻みで決まります(500mm/s で 0.5mm，1,500mm/s で 1.5mm)．

### 3.6 区画の境界での時間の使い方

探索では，区画の境界で「壁を読む → 地図を書く → 経路を計算し直す → 次の動きを決める」をします．
この計算(`SearchPlanner_Step`)の時間は，ログの `STEP_INFO` の `plan_ms` に残ります．
はじめは 27〜28ms かかっていましたが，計算を途中で止める(`Dijkstra_ComputeFrom`)・バケツのキュー・コンパイルの最適化 `-O2` で **0〜3ms** になりました(2026-10-08 のログ．`development_log.md` 12章)．

それでも，計算の間に機体は進みます．そこで次の2つの工夫をしています．

1. **壁を境界の 12mm 手前で読む**(`SEARCH_WALL_READ_BEFORE_MM`): 500mm/s で 24ms 早く読むので，計算(最大 3ms ≒ 1.5mm)が終わってから境界に着きます．スラロームの前壁補正の範囲(曲がり始め ± 15mm)の手前側も使えるようにするためでもあります．
2. **位置は「目標の距離の絶対値」で決める**: 次の境界は「今から 180mm」ではなく「目標の距離が ○○mm になる所」で表します．計算の間に進んだ分は，次の動きの距離から自然に引かれます(6.5)．

### 3.7 周期と時間の一覧

| 項目 | 値 | 場所 |
|---|---|---|
| 制御の周期 | 1ms | TIM6，`CONTROL_DT_S` |
| 壁センサーの光の安定待ち | 50µs × 5 | `sensor.c` の `IR_SETTLE_US` |
| PWM の周波数 | 20kHz | TIM2 |
| 電池の電圧のならし | IIR 係数 0.1(時定数 約 9.5ms，計算) | `BATTERY_IIR_ALPHA` |
| 車輪速度のループ | 時定数 約 18ms(計算．7.3) | `VELOCITY_KP`，`VELOCITY_FF_ACC_*` |
| 角度のずれが縮む速さ | 時定数 0.06s(計算．7.4) | `ANGLE_KP`，`ANGULAR_KP` |
| 位置のずれが縮む速さ | 時定数 0.1s(計算．7.5) | `POSITION_KP` |
| 壁の制御のオフセットを変える速さ | 最大 90°/s | `WALL_OFFSET_RATE_DPS` |
| 壁の切れ目を調べる間隔 | 2mm 進むごと | `WALL_EDGE_STEP_MM` |
| フェイルセーフ(電圧低下) | 7.0V 未満が 500ms 続いたら | `FAILSAFE_LOW_VOLTAGE_*` |
| フェイルセーフ(速度の偏差) | 500mm/s を超えて 100ms 続いたら | `FAILSAFE_VEL_ERR_*` |
| フェイルセーフ(角速度) | 1500°/s を超えて 10ms 続いたら | `FAILSAFE_GYRO_*` |
| 手かざし | FL > 350 が 50ms 続いて，下がったら | `SENSOR_START_*` |
| 手を離してから走り出すまで | 1000ms(うち 500ms でジャイロのゼロ点を測り直す) | `SEARCH_START_DELAY_MS`，`GYRO_RECAL_MS` |
| 超信地旋回の前後の待ち | 100ms | `SEARCH_TURN_WAIT_MS` |
| 尻当て | 下がる 1200ms + 待ち 100ms + 40mm 進む | `SEARCH_SETPOS_*` |
| ゴールで止まっている時間 | 1000ms | `SEARCH_GOAL_WAIT_MS` |
| 1つの動きの打ち切り | 5000ms | `SEARCH_STEP_TIMEOUT_MS` |
| 探索・最短走行のログの間隔 | 5ms(5 tick に1行) | `SEARCH_LOG_DECIMATION` |
| ログのブロック | 24KB = 180 行 ≒ 0.9 秒(計算．34 列・5ms) | `LOGGER_STREAM_BLOCK_BYTES` |
| SD へ1ブロックを書く時間 | 平均 16〜30ms，最大 234ms(実測．PARTY) | `development_log.md` 5.17 |
| モード選択の画面 | 10ms ごとに見る．ボタンの読み直し 20ms | `mode_ui.c` |
| フェイルセーフの LED | 250ms ごとに点滅 | `failsafe.c` |
| エラー(SD の失敗)の LED | 100ms 周期で点滅 | `mode_ui.c` |

---

## 4. interface 層(ハードに触る層)

`Core/Src/interface/` と `Core/Inc/interface/`．HAL・CMSIS を呼んでよいのはこの層だけです．
どの関数も「ハードを1つ動かす・1つ読む」だけの薄いもので，判断は上の層に任せます．

| ファイル | 役割 | 主な関数 | 呼ぶ側 |
|---|---|---|---|
| `timer.c` | 1ms の割り込みの入口 | `HAL_TIM_PeriodElapsedCallback` | HAL(TIM6 の割り込み) |
| `sensor.c` | 壁センサーと電池を読む | `Sensor_ReadAll`，`Sensor_ReadBatteryRawBlocking` | 割り込み，`battery.c` |
| `encoder.c` | エンコーダの差 | `Encoder_GetDeltaL/R`，`Encoder_SyncDelta`，`Encoder_GetCountR` | `control_loop.c`，`mode_ui.c`，`main.c` |
| `motor.c` | PWM と向き | `Motor_Drive`，`Motor_Stop`，`Motor_Enable/Disable`，`Motor_Init` | `control_loop.c`，`fault_diag.c`，`main.c` |
| `gyro.c` | ジャイロ(SPI) | `ICM_Init`，`ICM_ReadGyro`，`ICM_CalibrateBlocking`，`ICM_GetOffset`，`ICM_Read/Write` | `main.c`，`control_loop.c` |
| `battery.c` | 電池の電圧 | `Battery_GetVoltage`，`Battery_MeasureVoltageBlocking` | `control_loop.c`，`main.c` |
| `button.c` | ボタン | `Button_IsPressed` | `mode_ui.c` ほか |
| `led.c` | LED(直結・シフトレジスタ) | `LED_SetDirectPattern`，`LED_SetShiftPattern` | app のあちこち |
| `uart.c` | バイト列を送る | `UART_WriteBytes` | `logger.c`，`sd_dump.c` |
| `flash.c` | 地図を flash に残す | `Flash_WriteUserData`，`Flash_ReadUserData` | `search_run.c` |
| `sdcard.c` | SD カード(ふつうの書き方・走りながら流す書き方) | `SDCard_*` | `logger.c`，`sd_dump.c`，`mode_ui.c` |
| `fault_diag.c` | HardFault の記録とリセットの原因 | `FaultDiag_*` | `stm32f4xx_it.c`，`main.c`，`search_run.c` |

ヘッダはどれも `global.h` と `params.h` を include します．HAL の型(`TIM_HandleTypeDef` など)はヘッダに出さず，`.c` の中で `main.h`・`tim.h` などを include します．
そのため，上の層は HAL を知らずに interface の関数を呼べます．

### 4.1 `timer.c`: 1ms の割り込みの入口

3.3 に全文を載せました．`htim->Instance != TIM6` で TIM6 以外を弾き，3つの関数を順に呼ぶだけです．
ヘッダ `interface/timer.h` には関数の宣言がありません(HAL が名前を決めているので，ここで宣言しない)．コメントで場所を示すだけです．

これが「interface が app を呼ぶ」唯一の所です．割り込みのコールバックは HAL が名前を決めていて，HAL の型を引数に取るので，interface に置くしかありません．
そこで中身を書かず，app の関数を呼ぶだけにして，例外を小さくしています．

### 4.2 `sensor.c`: 壁センサーと電池

**変数の置き場所**: 壁センサーの値は，このファイルで定義し，`global.h` で宣言しています．

```c
// Core/Src/interface/sensor.c
volatile uint16_t ad_r, ad_fr, ad_fl, ad_l, vabt;
```

```c
// Core/Inc/global.h
extern volatile uint16_t ad_r, ad_fr, ad_fl, ad_l, vabt;
```

| 変数 | 中身 | 書く | 読む |
|---|---|---|---|
| `ad_r`，`ad_fr`，`ad_fl`，`ad_l` | 壁センサーの値(点灯 − 消灯．0〜4095) | 割り込み(`Sensor_ReadAll`) | `control_loop.c`(壁の制御・壁切れ・ログ)，`search_run.c`(壁を読む・前壁補正)，`mode_ui.c`(手かざし)，`test_mode.c` など |
| `vabt` | 電池の電圧の AD 値(2回の平均) | 割り込み | `battery.c` |

`volatile` にしてあるのは，割り込みが書き，メインのループが何度も読むためです(コンパイラが「変わらない」と思って読み直しを省くのを防ぐ)．

**読み方**: 発光を消した値と点けた値の**差**を使います．外の光(照明・日光)の分が引かれて消えます．

```c
// TIM6は Prescaler=84-1 で 84MHz/84=1MHz、つまり1カウント=1us
static void tim6_wait_us(uint32_t us) {
  uint16_t start = __HAL_TIM_GET_COUNTER(&htim6);
  while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim6) - start) < us);
}

// 事前設定済みのrank(1→2→3→4→5→wrap→1…)を1つだけ進めて変換値を取得
static uint16_t adc_next(void) {
  HAL_ADC_Start(&hadc1);
  if (HAL_ADC_PollForConversion(&hadc1, ADC_TIMEOUT_MS) != HAL_OK) {
    return 0;
  }
  return HAL_ADC_GetValue(&hadc1);
}

void Sensor_ReadAll(void) {
  uint16_t r_on, fr_on, fl_on, l_on, r_off, fr_off, fl_off, l_off;

  // --- 1. 全LED消灯でOFF値を取得 (rank1..5: R, FR, FL, L, Vbat の順) ---
  HAL_GPIO_WritePin(IR_R_GPIO_Port,  IR_R_Pin,  GPIO_PIN_RESET);
  ...(FR，FL，L も消す)
  tim6_wait_us(IR_SETTLE_US);

  r_off  = adc_next(); // rank1
  fr_off = adc_next(); // rank2
  fl_off = adc_next(); // rank3
  l_off  = adc_next(); // rank4
  vabt   = adc_next(); // rank5 → 次はwrapしてrank1に戻る

  // --- 2. R ---
  HAL_GPIO_WritePin(IR_R_GPIO_Port, IR_R_Pin, GPIO_PIN_SET);
  tim6_wait_us(IR_SETTLE_US);
  r_on = adc_next(); // rank1
  HAL_GPIO_WritePin(IR_R_GPIO_Port, IR_R_Pin, GPIO_PIN_RESET);
  ...(3. FR，4. FL，5. L も同じ)

  uint16_t vabt2 = adc_next(); // rank5
  vabt = (uint16_t)(((uint32_t)vabt + vabt2) / 2); // 簡易平均でノイズ低減

  // --- 6. 差分計算（アンダーフロー防止） ---
  ad_r  = (r_on  > r_off ) ? (r_on  - r_off ) : 0;
  ...
}
```

- **ADC の設定(`adc.c`)**: スキャン(5 チャネル)・不連続モード(1回に1つ)・ソフトウェアで始める・12bit・取り込み 28 サイクル．
  `HAL_ADC_Start` を呼ぶたびに，次の rank を1つだけ変換します．rank は次の順です．

  | rank | チャネル | ピン | 中身 |
  |---|---|---|---|
  | 1 | CH2 | PA2 | `Sensor_R` |
  | 2 | CH1 | PA1 | `Sensor_FR` |
  | 3 | CH3 | PA3 | `Sensor_FL` |
  | 4 | CH0 | PA0 | `Sensor_L` |
  | 5 | CH10 | PC0 | `Vol_Check`(電池) |

  `sensor.c` のコメントにはチャネルの番号が別の数字で書いてありますが，センサーの並び(R → FR → FL → L → 電池)は `adc.c` と同じです．
  rank の並びを1つでも飛ばすと，次からの値が別のセンサーにずれます．そのため，消灯の値を読むときも5つ全部を順に読み，1周の最後に必ず電池を読んで rank 1 に戻しています．
- **1つずつ点ける**: 4つを同時に点けると，隣のセンサーの光を拾ってしまいます．点けて 50µs 待って読み，消してから次へ進みます．
- **待ちは TIM6 のカウンタ**: 割り込みの中では SysTick(`HAL_GetTick`)が進まないので `HAL_Delay` は使えません．TIM6 は 1µs で数えるので，その差で待ちます(3.3 の「TIM6 のカウンタとの関係」も参照)．
- **差が負にならないように**: 点灯が消灯より小さいとき(雑音)は 0 にします(`uint16_t` の引き算が回り込まないように)．
- **電池は2回読んで平均**: 1周の始めと終わりに読みます．
- 値は mm に直さず，AD の値のまま使います(しきい値・基準からのずれで足りるため．`development_log.md` 3.6 (3))．

**`Sensor_ReadBatteryRawBlocking`**: 発光は触らずに rank を1周させ，5つ目(電池)だけを返します．割り込みを始める前の起動時(`Battery_MeasureVoltageBlocking`)専用です．割り込みと同時に呼ぶと ADC を取り合います．

### 4.3 `encoder.c`: エンコーダ

TIM4(左)・TIM8(右)は，エンコーダの A/B 相の両方の縁で上下に数える 16bit のカウンタです(4逓倍)．
絶対の値ではなく，**前回読んだときからの差**を使います．

```c
static uint16_t s_last_l = 0;
static uint16_t s_last_r = 0;

void Encoder_SyncDelta(void) {
    s_last_l = __HAL_TIM_GET_COUNTER(&htim4);
    s_last_r = __HAL_TIM_GET_COUNTER(&htim8);
}

int16_t Encoder_GetDeltaL(void) {
    uint16_t now = __HAL_TIM_GET_COUNTER(&htim4);
    int16_t delta = (int16_t)(now - s_last_l); // 16bitラップアラウンドを利用した差分計算
    s_last_l = now;
    return delta;
}

uint16_t Encoder_GetCountR(void) {
    return (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);
}
```

| 関数 | 中身 | 呼ぶ所 |
|---|---|---|
| `Encoder_GetDeltaL/R` | 前回からの差(符号付き)．前回の値を今の値にする | 割り込み(`App_ControlTick`)だけ |
| `Encoder_SyncDelta` | 前回の値を今のカウンタに合わせる(次の差を 0 から数える) | `main.c`(割り込みを始める直前) |
| `Encoder_GetCountR` | 右のカウンタの今の値(前回の値は変えない) | `mode_ui.c`(右タイヤで選ぶ) |
| `Encoder_Init` | 2つのカウンタを始める | (今は `main.c` が HAL を直接呼んでいる) |

- `uint16_t` どうしの引き算を `int16_t` にすると，65535 → 0 と回り込んでも正しい差になります．1ms で ±32,767 パルスを超えなければ大丈夫です(1.5m/s で約 1,060 パルス)．
- 前回の値 `s_last_l/r` は，`Encoder_SyncDelta` から合わせられるように，関数の中の `static` ではなくファイルの `static` にしています．
- 差は「一度きり」です．同じ関数を2か所から呼ぶと差を取り合うので，割り込みだけが呼びます．メインで回転を知りたいときは `Encoder_GetCountR` を使います．
- 向き(前に進むとカウンタが増えるか減るか)は，`params.h` の `ENCODER_L_SIGN`(+1)・`ENCODER_R_SIGN`(−1)で logic 層(`odometry.c`)が直します．

### 4.4 `motor.c`: モーター

TIM2 の CH1(左)・CH4(右)が PWM，`Motor_*_CW` / `Motor_*_CCW` が向き，`Motor_STBY` がドライバ全体の有効・無効です．

```c
#define PWM_MAX 4199   // interface/motor.h

void Motor_Init(void) {        // PWM だけ始める。STBY は Low のまま
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
}

void Motor_Enable(void)  { HAL_GPIO_WritePin(Motor_STBY_GPIO_Port, Motor_STBY_Pin, GPIO_PIN_SET); }
void Motor_Disable(void) { HAL_GPIO_WritePin(Motor_STBY_GPIO_Port, Motor_STBY_Pin, GPIO_PIN_RESET); }

static void DriveWheel(GPIO_TypeDef *cw_port, uint16_t cw_pin,
                        GPIO_TypeDef *ccw_port, uint16_t ccw_pin,
                        uint32_t channel, int16_t value) {
    uint16_t pwm;
    if (value >= 0) {
        HAL_GPIO_WritePin(cw_port, cw_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(ccw_port, ccw_pin, GPIO_PIN_RESET);
        pwm = (uint16_t)value;
    } else {
        HAL_GPIO_WritePin(cw_port, cw_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(ccw_port, ccw_pin, GPIO_PIN_SET);
        pwm = (uint16_t)(-value);
    }
    if (pwm > PWM_MAX) pwm = PWM_MAX;
    __HAL_TIM_SET_COMPARE(&htim2, channel, pwm);
}

void Motor_Drive(int16_t left, int16_t right) { ... }   // 左右それぞれ DriveWheel

void Motor_Stop(void) {   // duty 0、向きのピンを両方 Low
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0);
    ...(4つの向きのピンを Low)
}
```

- 引数は**符号付きの PWM 値**(−4199〜+4199)で，符号で向きを切り替えます．呼ぶ側は向きを気にしなくてよいです．
- `PWM_MAX`(4199)は TIM2 の周期と同じ値です．`control_loop.c` が電圧を duty に直すときにも使います．
- 「正の値で前へ回る」ように配線とエンコーダの符号がそろえてあります(実機で確認済み．`ENCODER_R_SIGN` が −1 なのは，右のカウンタが前へ進むと減るため)．
- `Motor_Stop` で向きのピンを両方 Low にしたときに，ドライバが空転するかブレーキになるかは，ドライバの仕様によります(未確認)．

### 4.5 `gyro.c`: ジャイロ(ICM-42688-P)

SPI2(21MHz，モード 0)と，手で動かす CS(PA4)でつなぎます．

```c
void ICM_Init(void) {
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
    HAL_Delay(10);
    ICM_Write(0x11, 0x01);           // ソフトリセット
    HAL_Delay(10);
    ICM_Write(ICM_PWR_MGMT0, 0x0F);  // ジャイロ+加速度 有効化
    HAL_Delay(10);
    ICM_Write(ICM_GYRO_CONFIG0, 0x04); // ジャイロ ±2000dps / ODR 4kHz (divergence_v3と同じ設定値)
    HAL_Delay(1);
}

// 先頭アドレス(GYRO_DATA_X1)から6byte連続で読む(アドレス自動インクリメント)。
GyroData ICM_ReadGyro(void) {
    uint8_t tx = ICM_GYRO_X_H | 0x80;   // 0x25 | 読み出しの印
    uint8_t rx[6] = {0};
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi2, &tx, 1, 10);
    HAL_SPI_Receive(&hspi2, rx, 6, 10);
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
    GyroData g;
    g.x = (int16_t)((uint16_t)rx[0] << 8 | rx[1]);
    g.y = (int16_t)((uint16_t)rx[2] << 8 | rx[3]);
    g.z = (int16_t)((uint16_t)rx[4] << 8 | rx[5]);
    return g;
}
```

| 関数 | 中身 | 呼ぶ所・時期 |
|---|---|---|
| `ICM_Init` | ソフトリセット → 電源(PWR_MGMT0 = 0x0F) → 範囲と出力の周期(GYRO_CONFIG0 = 0x04) | `main.c`(起動時) |
| `ICM_Read`，`ICM_Write` | 1バイトの読み書き(読むときはアドレスに 0x80) | `main.c`(WHO_AM_I の表示) |
| `ICM_ReadGyro` | X・Y・Z を1回の SPI でまとめて読む(上位バイトが先) | 割り込みが動いた後は `App_ControlTick` だけ |
| `ICM_CalibrateBlocking(n)` | 100ms 待ってから n 回(1ms ごと)読んで平均し，ゼロ点にする | `main.c`(起動時．割り込みの前) |
| `ICM_GetOffset` | ゼロ点を返す | `App_ControlLoop_Init` |

- **変数**: ゼロ点 `s_offset`(`GyroOffset`，X・Y・Z，単位 LSB)をこのファイルに持ちます．`App_ControlLoop_Init` がこれを `control_loop.c` の `s_gyro_offset` に写し，その後の測り直し(走る前の 0.5 秒)は `control_loop.c` の側で行います(6.1)．
- **SPI を取り合わない**: 割り込みが始まった後は，割り込みだけが `ICM_ReadGyro` を呼びます．メインで値が欲しいときは `App_GetGyroRaw()` / `App_GetGyroZ_dps()` で，割り込みが最後に読んだ値を受け取ります．
- **単位の換算**は app 層(`control_loop.c`)で行います: `z_dps = GYRO_Z_SIGN × (raw − offset) / 16.4`．`GYRO_SENSITIVITY_LSB_PER_DPS` = 16.4 は ±2000dps の感度です．
- レジスタの値(0x0F，0x04)の意味はコードのコメントによるもので，データシートとの照合はこの記事ではしていません．

### 4.6 `battery.c`: 電池の電圧

```c
static float RawToVoltage(uint16_t raw) {
    return (float)raw * ADC_VREF_V / ADC_FULL_SCALE * BATTERY_DIVIDER_RATIO;
}
float Battery_GetVoltage(void) { return RawToVoltage(vabt); }      // 割り込みが読んだ最後の値
float Battery_MeasureVoltageBlocking(uint16_t samples) { ... }      // 起動時に ADC を直接読んで平均
```

- 換算: 電圧 = AD × 3.3 / 4095 × (33 + 20) / 20．`ADC_VREF_V`(3.3V)は想定の値です(未確認)．
- HAL には触りません(`vabt` を読むだけ)．そのため plant_sim(PC のシミュ)でも実機のこのファイルをそのまま使っています．
- ならし(IIR)はここではかけず，`app/failsafe.c` がかけます．制御の電圧 → duty の換算も，その「ならした値」を使います．

### 4.7 `button.c` と `led.c`

**ボタン**:

```c
bool Button_IsPressed(void) {
    return HAL_GPIO_ReadPin(Push_IN_1_GPIO_Port, Push_IN_1_Pin) == GPIO_PIN_RESET;
}
```

押すと Low になる(アクティブ Low)と仮定しています(プルアップの有無は回路図で確かめていない．ヘッダのコメント)．チャタリングの除去は呼ぶ側(`mode_ui.c`)で 20ms 置いて読み直します．

**LED**: 2種類あります．

| 種類 | 個数 | 関数 | 中身 |
|---|---|---|---|
| マイコン直結 | 6 | `LED_SetDirectPattern(uint8_t)` | bit0〜5 が `LED_1`〜`LED_6`．High で点く(実機で確認済み) |
| 74HC595 ×2 | 16 | `LED_SetShiftPattern(uint16_t)` | 16bit を上の bit から送ってからラッチする(途中の状態は出ない) |

```c
// MSBから送ると、最初に送ったbit15が2個目の595のQ7まで押し出され、
// 最後に送ったbit0が1個目の595のQ0に収まる。
void LED_SetShiftPattern(uint16_t pattern) {
    for (int i = LED_SHIFT_COUNT - 1; i >= 0; i--) {
        GPIO_PinState bit = ((pattern >> i) & 1u) ? GPIO_PIN_SET : GPIO_PIN_RESET;
        HAL_GPIO_WritePin(SER_595_GPIO_Port, SER_595_Pin, bit);
        Pulse(SCLK_595_GPIO_Port, SCLK_595_Pin);
    }
    Pulse(Latch_595_GPIO_Port, Latch_595_Pin);
}
```

直結の LED には機体の上の位置の名前を付けています(`led.h`)．エラーは「どこが光るか」で知らせます．

| ビット | 名前 | LED | 位置 | 主な使い方 |
|---|---|---|---|---|
| bit0 | `LED_FRONT_RIGHT` | LED_1 | 右前 | 壁を読んだ: 前の壁(左前と一緒) |
| bit1 | `LED_LEFT` | LED_2 | 左 | 壁を読んだ: 左の壁 |
| bit2 | `LED_FRONT_LEFT` | LED_3 | 左前 | 手かざしを感じている間 |
| bit3 | `LED_RIGHT` | LED_4 | 右 | 壁を読んだ: 右の壁 |
| bit4 | `LED_REAR_RIGHT` | LED_5 | 右後ろ | フェイルセーフ(電圧低下)の点滅 |
| bit5 | `LED_REAR_LEFT` | LED_6 | 左後ろ | SD の保存の失敗(`MODE_UI_LED_SD_ERROR`) |

直結の LED はシフトレジスタを通らないので，595 や配線が壊れていても光ります．そのため，エラーの表示は直結の LED に寄せています．
シフトレジスタの LED は，モードの番号・値の棒グラフ・電池の残りに使います．U6 のはんだの不良で，確実に光るのは LED1〜7 です(`mode_ui.c` の `MODE_UI_BAR_LED_COUNT`)．

### 4.8 `uart.c` と `printf`

- `printf` は `main.c` の `__io_putchar` で USART1 に1文字ずつ送ります(`HAL_UART_Transmit`，待つ)．`setbuf(stdout, NULL)` で貯めずに送ります．115200bps なので，1文字に約 87µs かかります(計算)．
- `UART_WriteBytes(data, len)` は，ログの生のバイト列(float の並び)を送ります．`HAL_UART_Transmit` の長さは 16bit なので，32KB ずつに分けて送ります．
- **走っている間は `printf` しない**のが決まりです．待たされるので，境界での処理が遅れます．探索の区画ごとの記録は RAM に貯め，走り終わってから出します(`search_run.c` の `PrintResult`)．

### 4.9 `flash.c`: 地図を flash に残す

探索で作った地図(`WallMap`，256 バイト)を，電源を切っても残る flash に書き，最短走行のモードで読みます(BlueEyes の `store_map_in_flash` と同じ使い方)．

| 項目 | 値 |
|---|---|
| 場所 | セクタ 11(`0x080E0000`〜，128KB．flash の最後) |
| 形 | 見出し 16 バイト(印 `"YMAP"` = `0x50414D59`，長さ，各バイトの合計，予備) + データ |
| 書き方 | セクタを消す → 4 バイトずつ書く → 読み直して比べる |
| 読み方 | 印・長さ・合計を確かめてから写す．どれかが違えば false |

```c
bool Flash_WriteUserData(const void *data, uint32_t len) {
    ...
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(...);
    FLASH_EraseInitTypeDef erase = {
        .TypeErase = FLASH_TYPEERASE_SECTORS,
        .Sector = FLASH_USER_SECTOR,     // FLASH_SECTOR_11
        .NbSectors = 1,
        .VoltageRange = FLASH_VOLTAGE_RANGE_3, // 2.7〜3.6V(32bit 単位で書く)
    };
    bool ok = (HAL_FLASHEx_Erase(&erase, &bad_sector) == HAL_OK)
           && ProgramWords(FLASH_USER_ADDR, (const uint8_t *)&h, sizeof(h))
           && ProgramWords(FLASH_USER_ADDR + sizeof(h), (const uint8_t *)data, len);
    HAL_FLASH_Lock();
    return ok && memcmp((const void *)(FLASH_USER_ADDR + sizeof(h)), data, len) == 0;   // 読み直して確かめる
}
```

- **プログラムがこのセクタに入らないように**，リンカスクリプト(`STM32F405RGTX_FLASH.ld`)の FLASH を 1024K − 128K = **896K** にしています．
- **消すのに 1〜2 秒かかり，その間は flash から命令を読めません**(割り込みも待たされる)．そのため，制御を止め，モーターを止めているとき(探索の終わり)だけ呼びます(ヘッダのコメント)．

### 4.10 `sdcard.c`: SD カード

SD カードは SDIO(4bit) + DMA + FatFs でつなぎます．書き方は2つあります．

| 書き方 | 関数 | 使う所 | 特徴 |
|---|---|---|---|
| ふつう(FatFs) | `SDCard_OpenNewSequential`，`SDCard_Write`，`SDCard_Close` | 試験モードの保存(`Logger_SaveFile`) | 書き終わるまで戻らない(待つ) |
| 走りながら流す | `SDCard_StreamOpen`，`SDCard_StreamWrite`，`SDCard_StreamPoll`，`SDCard_StreamClose` | 探索・最短走行・PARTY・SENSOR_SPIN のログ(`Logger_Stream*`) | DMA を始めるだけで戻る(待たない) |

**変数**(すべてファイルの `static`):

| 変数 | 中身 |
|---|---|
| `s_mounted` | マウントできたか |
| `s_file_open`，`s_file`(`FIL`) | 開いているファイル(同時に1つだけ) |
| `s_written_total` | 今のファイルに書いたバイト数(診断用) |
| `s_clmt[64]` | 高速シークのクラスタの対応表(流す方式) |
| `s_stream_open`，`s_stream_reserve`，`s_stream_state` | 流す方式の状態 |
| `s_stream_buf`，`s_stream_off`，`s_stream_left`，`s_stream_run` | 今送っているデータ・ファイルの中の位置・残り・今の DMA のセクタ数 |

FatFs の本体の変数(`SDFatFS`，`SDPath`)は `FATFS/App/fatfs.c` にあります(CubeMX が作る)．

**(1) マウント**

```c
bool SDCard_Mount(void) {
    MX_SDIO_SD_Init();                     // .ioc で「関数を呼ばない」にしたので、ここで設定する
    FRESULT res = f_mount(&SDFatFS, SDPath, 1);   // 今すぐマウントする
    s_mounted = (res == FR_OK);
    ...
}
```

`f_mount` の中で `BSP_SD_Init`(`FATFS/Target/bsp_driver_sd.c`)が `HAL_SD_Init` を呼び，4bit に切り替えます．カードがないと HAL の初期化のタイムアウトで数秒かかることがあります．
失敗しても `false` を返すだけで，機体は動きます(ログが SD に残らないだけ)．

**(2) 生成コードの不具合を `__weak` の上書きで直す**

CubeMX が作る `sd_diskio.c`(DMA の型)は，カードが前の書き込みを内部で処理している間(PROGRAMMING．数 ms)に次の操作を始めると，`FR_INVALID_OBJECT` で失敗します．
生成ファイルは触らず(生成し直すと消えるため)，`bsp_driver_sd.c` の `__weak` 関数を，同じ名前で `sdcard.c` に定義し直しています．

```c
#define SD_READY_TIMEOUT_MS 500

static bool WaitCardReady(uint32_t timeout_ms) {          // TRANSFER(待機)に戻るまで待つ
    uint32_t t0 = HAL_GetTick();
    while (HAL_SD_GetCardState(&hsd) != HAL_SD_CARD_TRANSFER) {
        if (HAL_GetTick() - t0 >= timeout_ms) return false;
    }
    return true;
}

uint8_t BSP_SD_GetCardState(void) {
    return WaitCardReady(SD_READY_TIMEOUT_MS) ? SD_TRANSFER_OK : SD_TRANSFER_BUSY;
}
uint8_t BSP_SD_ReadBlocks_DMA(uint32_t *pData, uint32_t ReadAddr, uint32_t NumOfBlocks) { ...(待ってから始める) }
uint8_t BSP_SD_WriteBlocks_DMA(uint32_t *pData, uint32_t WriteAddr, uint32_t NumOfBlocks) { ...(待ってから始める) }
```

**(3) ファイルの番号**

`dir/prefix_NNNN.ext` の NNNN を 1 から順に探し，`.csv` でも `.bin` でも，送った後の `sent/` の中でも使われていない番号にします(`NumberUsed`)．
PC で `.bin` から `.csv` を作ったときに，昔の同じ番号の `.csv` とぶつからないようにするためです．

**(4) 512 バイトにそろえる**

書くデータのファイルの中の位置とメモリの番地がセクタ(512 バイト)の区切りにそろっていないと，`sd_diskio` は1セクタずつ別のバッファに写して書く遅い道を通ります．
ログのファイルの先頭をちょうど 512 バイトにしたら，追記が 1.2 秒 → 0.08 秒になりました(`development_log.md` 5.15)．
バッファも `__attribute__((aligned(4)))` で 4 バイトの区切りに置いています(DMA の条件)．

**(5) 走りながら流す(待たない書き込み)**

`f_write` は書き終わるまで戻らず，SD は時々数百 ms 待たせます(最大 0.6 秒ほど)．走っている間にメインがそこで止まると，境界の処理が遅れます．
そこで，**FatFs を通さずにカードのセクタへ直接 DMA で書き，始めるだけで戻る**書き方を作りました．

1. ファイルを先に決めた大きさ(32MB)まで伸ばして，場所を確保する(書き込みで開いたファイルは，終わりより先へ `f_lseek` すると伸びる)．
2. FatFs の高速シーク(`_USE_FASTSEEK` = 1)の「クラスタの対応表」(`cltbl`)を作らせる．
3. ファイルの中の位置 → カードのセクタ番号を，その表から自分で計算する．

```c
bool SDCard_StreamOpen(const char *dir, const char *prefix, const char *ext, uint32_t reserve, ...) {
    ...
    FRESULT res = f_lseek(&s_file, reserve);          // 先に伸ばして領域を確保する
    if (res != FR_OK || f_size(&s_file) != reserve || f_sync(&s_file) != FR_OK) { ... }
    s_clmt[0] = STREAM_CLMT_ITEMS;                    // クラスタの対応表を作る
    s_file.cltbl = s_clmt;
    res = f_lseek(&s_file, CREATE_LINKMAP);
    ...
}

// ファイルの中の位置 off(セクタ境界)の、カードのセクタ番号と、そこから連続しているセクタ数
static bool OffsetToSector(uint32_t off, uint32_t *sector, uint32_t *contig) {
    FATFS *fs = s_file.obj.fs;
    uint32_t clsz = (uint32_t)fs->csize * 512u;
    uint32_t cl = off / clsz;             // 何番目のクラスタか
    uint32_t in_cl = (off % clsz) / 512u; // クラスタの中の何番目のセクタか
    const DWORD *t = &s_clmt[1];          // (クラスタ数, 始まりのクラスタ) の組の並び。0 で終わり
    while (t[0] != 0) {
        if (cl < t[0]) {
            uint32_t clst = t[1] + cl;
            *sector = fs->database + (clst - 2u) * fs->csize + in_cl;
            *contig = (t[0] - cl) * fs->csize - in_cl;
            return true;
        }
        cl -= t[0];
        t += 2;
    }
    return false;
}
```

FAT のデータ領域の最初のクラスタの番号は 2 なので，「セクタ番号 = データ領域の始まり + (クラスタ番号 − 2) × クラスタの大きさ + クラスタの中の位置」です．
確保した領域が途中で途切れていても(断片化)，連続している所までで DMA を分けます．対応表は 64 語(途切れ 31 か所まで)です．

書き込みは状態機械です．メインは待ちのループの中で `SDCard_StreamPoll()` を何度も呼び，そのたびに次へ進めるだけで，すぐ戻ります．

```
IDLE ──StreamWrite──► WAIT ──カードが TRANSFER──► DMA ──DMA が終わった──► WAIT ──残り 0──► IDLE
                        ▲                                                   │
                        └──────────── 残りあり(次の連続した所) ──────────────┘
```

```c
int SDCard_StreamPoll(void) {
    switch (s_stream_state) {
        case STREAM_DMA:
            if (HAL_SD_GetState(&hsd) != HAL_SD_STATE_READY) return 1; // まだ送っている
            if (HAL_SD_GetError(&hsd) != HAL_SD_ERROR_NONE) { ...; return -1; }
            s_stream_buf += s_stream_run * 512u;
            s_stream_off += s_stream_run * 512u;
            s_stream_left -= s_stream_run * 512u;
            s_stream_state = STREAM_WAIT; // カードが書き終わる(PROGRAMMING → TRANSFER)のを待つ
            return 1;
        case STREAM_WAIT:
            if (HAL_SD_GetCardState(&hsd) != HAL_SD_CARD_TRANSFER) return 1; // カードが書いている
            if (s_stream_left == 0) { s_stream_state = STREAM_IDLE; return 0; }
            StreamStartRun();      // 次の連続した所の DMA を始める(HAL_SD_WriteBlocks_DMA)
            return (s_stream_state == STREAM_ERROR) ? -1 : 1;
        case STREAM_IDLE:
            return 0;
        ...
    }
}
```

- 戻り値: 0 = 書き終わった(次を書ける)，1 = 書いている，−1 = 失敗．
- `HAL_SD_GetCardState` はカードにコマンド(CMD13)を送るので，`logger.c` の側で 1ms に1回までにしています．
- 終わるとき(`SDCard_StreamClose`)は，残りが書き終わるのを最大 2 秒待ち，対応表を外してから，書いた所までに縮めて(`f_truncate`)閉じます．
- こうすると，FatFs の設定(`_USE_EXPAND`)を変えずに済みます(`.ioc` の設定を変えないため)．

**(6) SD_DUMP 用**

`SDCard_ListCsv`(フォルダの一覧．`sent/` と隠しフォルダは除く)，`SDCard_ListUnsent`，`SDCard_MoveToSent`(送ったファイルを `sent/<元のパス>` へ移す．消さない)，`SDCard_OpenRead`，`SDCard_Read`．
`FILINFO` は長い名前のために1つ約 270 バイトあるので，スタックではなく `static` に置いています．

### 4.11 `fault_diag.c`: 止まった原因を残す

走っている最中に止まった原因を後から調べるための仕込みです．

**HardFault のとき**(`stm32f4xx_it.c` の `HardFault_Handler` の USER CODE):

```c
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
  __asm volatile(
      "mov r0, sp\n"
      "mov r1, lr\n"
      "b FaultDiag_HardFault\n");
  /* USER CODE END HardFault_IRQn 0 */
  ...
}
```

`FaultDiag_HardFault(sp, exc_return)` は次をします．

1. **モーターを止める**(`Motor_Stop`，`Motor_Disable`)．PWM はタイマーが出し続けるので，止めないと回り続けます．
2. 例外に入ったときに CPU が積んだレジスタ(r0〜r3，r12，lr，pc，psr)の場所を，`EXC_RETURN` の bit2 で MSP か PSP かを見て探す．
3. 止まった命令のアドレス(pc)・呼んだ所(lr)・原因のレジスタ(`CFSR`，`HFSR`，`MMFAR`，`BFAR`)を **CCMRAM の `s_record`** に残す(`__attribute__((section(".ccmram")))`)．
   CCMRAM は起動の処理(`startup_stm32f405rgtx.s`)でゼロにも初期値の写しもされないので，リセットしても値が残ります(電源を切ると消える)．
   電源を入れた直後のでたらめな値と見分けるため，印(`"FAUT"`)と検査の値(合計の反転)を付けます．
4. LED を左右交互に速く点滅させる(3 秒)．HardFault の中では SysTick が進まないので，CPU のサイクル数(`DWT->CYCCNT`)で待ちます．
5. `NVIC_SystemReset()` で自分でリセットする．

**起動したとき**: `FaultDiag_ReadAtBoot()` が `RCC->CSR` のリセットの原因(BOR，PIN，POR，SOFT，IWDG，WWDG，LPWR)と前回の記録を読み，どちらも消します．
`FaultDiag_Print()` がシリアルに出し，探索・最短走行の始めには `LogBootInfo()`(`search_run.c`)がログのイベント(`BOOT`，`FAULT_PC`，`FAULT_REG`)にも入れます．

固まった(無限ループ・割り込みが止まらない)場合は HardFault にならないので，これでは分かりません(ヘッダのコメント)．

### 4.12 interface 層と他の層のつながり

```
                     ┌──────────── app ────────────┐
                     │ control_loop  mode_ui  ...  │
                     └──┬────────┬────────┬────────┘
      Encoder_GetDelta* │ Motor_*│ ICM_*  │ LED_*，Button_IsPressed，SDCard_*，Flash_*
                        ▼        ▼        ▼
                     ┌──────────── interface ──────┐ ◄── 割り込み(HAL) ── HAL_TIM_PeriodElapsedCallback
                     └──┬──────────────────────────┘                          │
                        │ HAL_*                                                ├─► Sensor_ReadAll (interface)
                        ▼                                                      ├─► App_ControlTick (app)
                     CubeMX のコード・HAL                                       └─► Logger_Sample (app)

   global.h の ad_*，vabt: sensor.c が定義して書き，app(と logic に渡す構造体)が読む
```

- interface の関数を呼ぶのは app と `main.c` だけです．logic は interface を呼びません．
- 壁センサーの値は，app が `WallSensorValues`(logic の型)に詰めてから logic に渡します(`WallSense_Judge`，`WallControl_Update`)．logic は `ad_*` を直接読みません．

---

## 5. logic 層(計算の層)

`Core/Src/logic/` と `Core/Inc/logic/`．入力を受け取って出力を返す計算だけを置きます．

- HAL・interface を呼ばず，`global.h` と `params.h` と logic の中のヘッダだけを include します．
- 状態は呼ぶ側が持つ構造体に入れます(例: `PID_t`，`VelocityProfile`，`WallControl`，`SearchPlanner`)．関数は構造体のポインタを受け取って更新します．
- 例外として，迷路の計算は大きな作業領域(キューなど)をファイルの `static` に1つだけ置いて共有しています(RAM を節約するため)．そのため**同じ計算を同時に呼べません**(割り込みとメインから同時に呼ばない)．今は迷路の計算はメインからしか呼ばないので問題になりません．
- 同じソースを PC でもコンパイルします(`tools/maze_sim/build.sh`，plant_sim の `build.sh`)．

| フォルダ | ファイル | 中身 |
|---|---|---|
| `state_estimation/` | `kinematics.c`，`odometry.c`(`gyro_fusion.h` は空) | 車輪の速さ ↔ 機体の速さ，自己位置 |
| `control/` | `pid.c`，`velocity_pid.c`，`velocity_profile.c`，`wall_control.c`，`slalom.c`(`position_pid.h` は空) | PID，台形，壁の制御，スラロームの形 |
| (直下) | `wall_sense.c`，`command.c` | 壁の判定，走りの指令(`Action`) |
| `maze/` | `maze_types.h`，`wall_map.c`，`step_map.c`，`priority_queue.c`，`bucket_queue.c`，`dijkstra.c`，`search_planner.c`，`run_path.c`，`time_dijkstra.c`，`maze_print.c` | 迷路の地図，足立法，Dijkstra，探索の判断，最短走行の指令と時間 |

### 5.1 `state_estimation/`: 運動学とオドメトリ

**`kinematics.c`**: 左右の車輪の速さと，機体の並進・回転の速さを変換します．

```c
typedef struct { float left_mm_s; float right_mm_s; } WheelVelocity;
typedef struct { float linear_mm_s; float angular_rad_s; } RobotVelocity; // 回転は反時計回りが正

RobotVelocity Kinematics_WheelToRobot(WheelVelocity wheel) {
    RobotVelocity r;
    r.linear_mm_s   = (wheel.left_mm_s + wheel.right_mm_s) / 2.0f;
    r.angular_rad_s = (wheel.right_mm_s - wheel.left_mm_s) / TREAD_WIDTH_MM;
    return r;
}

WheelVelocity Kinematics_RobotToWheel(RobotVelocity robot) {
    float turn_term = (robot.angular_rad_s * TREAD_WIDTH_MM) / 2.0f;
    WheelVelocity w;
    w.left_mm_s  = robot.linear_mm_s - turn_term;
    w.right_mm_s = robot.linear_mm_s + turn_term;
    return w;
}
```

- v = (v_L + v_R)/2，ω = (v_R − v_L)/T(T はトレッド)．
- `TREAD_WIDTH_MM`(64.75)は設計値ではなく，ジャイロで測った回り方に合わせた**実効値**です(タイヤの接地点のずれや横滑りを含む)．
- `Kinematics_RobotToWheel` は速度だけでなく，加速度の変換にも使います(線形なので同じ式でよい)．制御では「目標の速度」「FF 用の速度」「FF 用の加速度」の3回呼びます(7.3)．

**`odometry.c`**: エンコーダの差から車輪の速さを求め，自己位置(x，y，θ)を足し込みます．

```c
WheelVelocity Odometry_Update(Odometry_t *odo, int16_t delta_l, int16_t delta_r, float dt) {
    WheelVelocity wheel = { 0.0f, 0.0f };
    if (dt <= 0.0f) return wheel;
    wheel.left_mm_s  = (ENCODER_L_SIGN * (float)delta_l) * MM_PER_PULSE / dt;
    wheel.right_mm_s = (ENCODER_R_SIGN * (float)delta_r) * MM_PER_PULSE / dt;
    RobotVelocity robot = Kinematics_WheelToRobot(wheel);
    odo->pose.x_mm      += robot.linear_mm_s * cosf(odo->pose.theta_rad) * dt;
    odo->pose.y_mm      += robot.linear_mm_s * sinf(odo->pose.theta_rad) * dt;
    odo->pose.theta_rad += robot.angular_rad_s * dt;
    return wheel;
}
```

- 換算は `params.h` の式です: `ENCODER_PULSES_PER_REV = 4096 × 4 × 42 / 13`(≒ 52,933．タイヤ1回転あたり)，`MM_PER_PULSE = π × 23.81 / ENCODER_PULSES_PER_REV`(≒ 0.001413mm)．
- 戻り値の車輪の速さは制御(車輪速度のループ)に使います．
- `pose`(x，y，θ)は車輪だけで足し込んだもので，**制御には使っていません**．TEST モードの表示とログの `x_mm` 列だけです．向きの制御はジャイロ，進んだ距離は左右の平均を `control_loop.c` で足し込んだ値を使います．
- `gyro_fusion.h` は中身のないヘッダです(ジャイロとエンコーダを混ぜる計算を置く予定の場所)．

### 5.2 `control/pid.c` と `velocity_pid.c`: PID

```c
typedef struct {
    float kp; float ki; float kd;
    float integral;
    float prev_error;
} PID_t;

float PID_Update(PID_t *pid, float error, float dt, float output_min, float output_max) {
    float derivative = (dt > 0.0f) ? (error - pid->prev_error) / dt : 0.0f;
    pid->prev_error = error;

    float output = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;

    if (output <= output_max && output >= output_min) {   // 飽和していないときだけ
        pid->integral += error * dt;                        // 積分を進める
        output = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
    }

    if (output > output_max) output = output_max;
    if (output < output_min) output = output_min;
    return output;
}
```

- 式は u = Kp·e + Ki·∫e dt + Kd·de/dt．
- **積分を止める(アンチワインドアップ)**: 出力が上限・下限に張り付いている間は積分を進めません．張り付いたまま積分を続けると，I 項が溜まりすぎて，目標に届いた後に大きく行き過ぎます．
  尻当てで壁に押し付けている間(車輪が止まり，偏差が残り続ける)も，出力の上限を下げることで，この仕組みで積分が止まります(7.9)．
- 微分は誤差の微分ですが，今は `VELOCITY_KD = 0` で使っていません．

`velocity_pid.c` は左右の `PID_t` を1組にしたものです．

```c
typedef struct {
    PID_t left;
    PID_t right;
    float output_min;   // VELOCITY_PID_OUTPUT_MIN = −BATTERY_FULL_V(−8.4V)
    float output_max;   // VELOCITY_PID_OUTPUT_MAX = +8.4V
} VelocityPID;

void VelocityPID_Init(VelocityPID *vpid);    // params.h の VELOCITY_KP/KI/KD と出力の範囲を入れて Reset
void VelocityPID_Reset(VelocityPID *vpid);   // 積分と前回の誤差を 0 に
WheelVelocity VelocityPID_Update(VelocityPID *vpid, WheelVelocity target, WheelVelocity actual, float dt);
```

戻り値の型は `WheelVelocity` ですが，中身は**電圧 [V]** です(左右2つの値を入れる箱として使っている)．
電圧を PWM に直すのは app 層(`control_loop.c` の `VoltageToPWM`)の仕事です．`PWM_MAX` は interface 層の値なので，logic からは参照しません．
`position_pid.h` は中身のないヘッダです(位置の制御は `control_loop.c` の中で P だけを計算している)．

### 5.3 `control/velocity_profile.c`: 台形の目標

直進・超信地旋回・スラロームの角速度は，すべて同じ台形のコードで作ります．
超信地旋回とスラロームでは「距離 = 角度 [deg]，速さ = 角速度 [dps]，加速度 = 角加速度 [dps²]」として使います．

```c
typedef struct {
    // 指令
    float distance_mm; // 進む距離(>0)
    float v_max;       // 最高速度
    float v_end;       // 終点の速度(0なら止まる)
    float accel;       // 加速度の大きさ
    float decel;       // 減速度の大きさ(VelocityProfile_Start なら accel と同じ)
    // 現在の目標(Stepで更新)
    float pos_mm;      // 開始からの目標位置
    float v;           // 目標速度
    float a;           // 目標加速度(このtickで実際にかけた値)
    bool decelerating; // 減速に入った(以後は加速に戻らない)
    bool done;         // 距離を進み終えた
} VelocityProfile;

void VelocityProfile_Start(VelocityProfile *p, float distance_mm, float v_start, float v_max, float v_end, float accel);
void VelocityProfile_StartAD(VelocityProfile *p, float distance_mm, float v_start, float v_max, float v_end,
                             float accel, float decel);   // 減速度だけ別(最短走行の直進)
void VelocityProfile_Step(VelocityProfile *p, float dt);
```

```c
void VelocityProfile_Step(VelocityProfile *p, float dt) {
    if (p->done) { p->v = p->v_end; p->a = 0.0f; return; }

    float remaining = p->distance_mm - p->pos_mm;

    // 減速開始の判定: 今の速度からv_endまで減速するのに要る距離に、1tick先の位置が入ったら減速に入る
    if (!p->decelerating) {
        float decel_dist = 0.0f;
        if (p->v > p->v_end) decel_dist = (p->v * p->v - p->v_end * p->v_end) / (2.0f * p->decel);
        if (remaining - p->v * dt <= decel_dist) p->decelerating = true;
    }

    float a_cmd;
    if (p->decelerating) {
        // 残りの距離でちょうどv_endになる減速度を毎tick計算し直す
        if (remaining > 1e-6f && p->v > p->v_end) {
            a_cmd = -(p->v * p->v - p->v_end * p->v_end) / (2.0f * remaining);
            if (a_cmd < -PROFILE_DECEL_MARGIN * p->decel) a_cmd = -PROFILE_DECEL_MARGIN * p->decel;  // 1.5 倍まで
        } else {
            a_cmd = 0.0f;
        }
    } else if (p->v < p->v_max) {
        a_cmd = p->accel;  // 加速
    } else if (p->v > p->v_max) {
        a_cmd = -p->decel; // 上限より速く始めた(走りながら遅い指令に切り替えた)
    } else {
        a_cmd = 0.0f;      // 等速
    }

    float v_next = p->v + a_cmd * dt;
    ...(上限・下限・0 で止める)
    p->pos_mm += 0.5f * (p->v + v_next) * dt;   // 台形の面積で進める
    p->a = (v_next - p->v) / dt;                // クランプ後に実際にかけた加速度
    p->v = v_next;

    bool reached = p->pos_mm >= p->distance_mm - 1e-3f;
    bool slowed = p->decelerating && p->v <= p->v_end && (p->v_end > 0.0f || p->v <= 0.0f);
    if (reached || slowed) { p->done = true; p->v = p->v_end; p->a = 0.0f; }
}
```

- **減速に入る時刻**: 「1 tick 先の位置」が減速に要る距離に入ったら減速を始めます．距離が短く最高速度に届かないときは，自然に三角形になります．
- **減速度を毎 tick 計算し直す**: 減速度を固定にすると，1ms の刻みの誤差で，終点に速度が残ったまま着いたり手前で止まったりします．
  「残りの距離 d で v から v_end にする」減速度 a = (v² − v_end²)/(2d) を毎回計算すれば，ちょうど終点で v_end になります．上限(指定の 1.5 倍)は，計算が暴れたときの保険です．
- **加速度も目標として出す**: `p->a` は FF(加速に要る電圧)に使います．上限で切った後の「実際にかけた値」にしてあるので，FF が実際の目標の変化と合います．
- **走りながら次の指令へつなぐ**: `v_start` に今の速さを渡すと，止まらずに続けられます(`control_loop.c` の `UpdateProfile` が今の目標速度を渡す)．今の速さが新しい `v_max` より速いときは，すぐに上限まで減速します．
- 例(計算): 1,080mm を 300mm/s・2,000mm/s² で走ると 3.750 秒，止まった位置は 1,080.000mm．真ん中から境界まで(90mm)を 0 → 500mm/s で走ると 305ms．

この計算は，機体の割り込みだけでなく，スラロームの形の計算(`slalom.c`)，PC の turn_sim(MATLAB の `yc.profile_step`．同じ手順を書き写したもの)でも同じものを使います．
「機体と同じ計算を PC でもする」ことで，シミュレーションと実機の違いを物理(滑りなど)だけにする考えです(`development_log.md` 3.6 (7))．

### 5.4 `control/wall_control.c`: 壁の制御

直進中に，左右の壁センサーの値が「真ん中にいるときの値」からずれた分に比例して，向きを少しずらします．出力は**向きのオフセット [deg]** で，制御の側が「迷路の軸の向き + オフセット」を目標の向きにします(7.6)．

```c
typedef struct {
    uint16_t last_value;   // 前に比べたときの値
    float last_dist_mm;    // 前に比べたときの距離
    float hold_until_mm;   // この距離までは使わない(切れ目・柱の横)
} WallSideState;

typedef struct {
    WallSideState left;
    WallSideState right;
    bool started;          // Reset 後、最初の Update で比べる基準を取ったか
} WallControl;

// WALL_EDGE_STEP_MM 進むごとに値を比べ、急に変わっていたら、しばらく使わないようにする。
static bool SideUsable(WallSideState *s, uint16_t value, uint16_t threshold, float dist_mm) {
    if (dist_mm - s->last_dist_mm >= WALL_EDGE_STEP_MM) {
        int32_t diff = (int32_t)value - (int32_t)s->last_value;
        if (diff > WALL_EDGE_DIFF || diff < -WALL_EDGE_DIFF) {
            s->hold_until_mm = dist_mm + WALL_EDGE_HOLD_MM;
        }
        s->last_value = value;
        s->last_dist_mm = dist_mm;
    }
    return value > threshold && dist_mm >= s->hold_until_mm;
}

float WallControl_Update(WallControl *wc, WallSensorValues v, float dist_mm, float speed_mm_s,
                         bool *used_left, bool *used_right) {
    ...(最初の呼び出しで基準を取る)
    bool use_l = SideUsable(&wc->left, v.l, WALL_TH_L, dist_mm);
    bool use_r = SideUsable(&wc->right, v.r, WALL_TH_R, dist_mm);
    ...
    float err_l = (float)v.l - (float)WALL_REF_L; // 正: 左の壁に近い
    float err_r = (float)v.r - (float)WALL_REF_R; // 正: 右の壁に近い
    float err;
    if (use_l && use_r)  err = err_l - err_r;
    else if (use_l)      err = 2.0f * err_l;
    else if (use_r)      err = -2.0f * err_r;
    else                 return 0.0f;

    float speed = (speed_mm_s > WALL_KP_MIN_V_MM_S) ? speed_mm_s : WALL_KP_MIN_V_MM_S;
    float kp = WALL_KP_DEG * (WALL_KP_REF_V_MM_S / speed);

    float offset = -kp * err;   // 左に寄っている(err > 0)なら右へ向ける(時計回り = 負)
    ...(±WALL_OFFSET_MAX_DEG で頭打ち)
    return offset;
}
```

| 値 | `params.h` | 意味 |
|---|---|---|
| `WALL_REF_L` / `WALL_REF_R` | 312 / 282 | 区画の真ん中にいるときの L / R |
| `WALL_TH_L` / `WALL_TH_R` | 180 / 150 | これを超えたら「壁がある」(使える) |
| `WALL_KP_DEG` | 0.03 deg/AD | 500mm/s のときのゲイン(誤差 100 で 3°) |
| `WALL_KP_REF_V_MM_S` / `WALL_KP_MIN_V_MM_S` | 500 / 100 | ゲインを合わせた速さ / これより遅いときはこの速さとして計算 |
| `WALL_OFFSET_MAX_DEG` | 5° | オフセットの上限 |
| `WALL_EDGE_STEP_MM` / `WALL_EDGE_DIFF` / `WALL_EDGE_HOLD_MM` | 2mm / 15 / 40mm | 2mm 進む間に 15 を超えて変わったら，その側を 40mm の間使わない |

- **片側だけのときは2倍**: 両側のときの誤差は (L − REF_L) − (R − REF_R) で，横に 1mm ずれると両側の変化が足されます．片側だけでも同じ大きさになるように2倍にします．
- **ゲインを 1/v に**: 横に戻る速さは「速さ × sin(オフセット)」なので，同じオフセットでも速いほど速く戻ります．ゲインを 1/v にすると，真ん中に戻るまでの時間が速さによらず同じになります．
- **切れ目では使わない**: 壁の切れ目や柱の横では値が急に変わり，「壁が遠くなった」と区別できません．ない壁に吸い寄せられないよう，急に変わった側はしばらく使いません．
  走りのログ(2026-10-07)で，切れ目では 5mm で 30〜170 変わり，寄っていくだけなら 5mm で 2 程度でした．比べる間隔は初め 5mm でしたが，見つけるまでに補正が漏れるので 2mm にしました．
- 状態(`WallControl`)は `control_loop.c` の `s_wall` で持ちます．直進を始めるたびに `WallControl_Reset` で履歴を捨てます．

### 5.5 `control/slalom.c`: スラロームの形

スラロームは，並進の速さ v を保ったまま，角速度だけを台形(角加速 → 一定 → 角減速)で動かして曲がる走り方です．
このファイルは，曲がる間にどれだけ前・横へ進むかを計算し，曲がる前後の直進の長さ(**オフセット**)を決めます．

```c
typedef struct {
    float v_mm_s;      // 並進の速さ
    float omega_dps;   // 最高角速度
    float alpha_dps2;  // 角加速度
    float angle_deg;   // 回る角度(正の値)
} SlalomParams;

typedef struct {
    float forward_mm;     // 曲がる間に、曲がり始めの向きへ進む距離
    float side_mm;        // 曲がる間に、曲がる側へ進む距離
    float forward_max_mm; // 曲がり始めの向きへ一番進んだ距離(180° で使う)
    float length_mm;      // 曲がる間に進む道のり(= v × 時間)
    float time_s;         // 曲がっている時間
} SlalomShape;

SlalomShape Slalom_ComputeShape(const SlalomParams *p) {
    SlalomShape s = { 0 };
    VelocityProfile prof;
    VelocityProfile_Start(&prof, p->angle_deg, 0.0f, p->omega_dps, 0.0f, p->alpha_dps2);
    // ISR と同じく、1tick ごとに角速度を進め、その tick の向きで v × dt だけ進む
    float theta = 0.0f;
    uint32_t ticks = 0;
    while (!prof.done && ticks < 100000u) {
        VelocityProfile_Step(&prof, CONTROL_DT_S);
        theta += prof.v * CONTROL_DT_S;
        float th = theta * DEG_TO_RAD;
        s.forward_mm += p->v_mm_s * cosf(th) * CONTROL_DT_S;
        s.side_mm += p->v_mm_s * sinf(th) * CONTROL_DT_S;
        if (s.forward_mm > s.forward_max_mm) s.forward_max_mm = s.forward_mm;
        ticks++;
    }
    s.time_s = (float)ticks * CONTROL_DT_S;
    s.length_mm = p->v_mm_s * s.time_s;
    return s;
}
```

**なぜ式ではなく 1ms ずつ足し込むか**: 機体は 1ms ごとに台形を進めて曲がるので，同じ計算をすれば離散化の誤差まで一致します．
PC の turn_sim も同じ計算をしていて，滑りを 0 にすると出口のずれは 0.00mm になります．

| 関数 | 中身 |
|---|---|
| `Slalom_Turn90Offsets(s, span, &pre, &post)` | 曲がり始めの向きに span，曲がる側へ span 移る旋回として，pre = span − forward，post = span − side．小回りは span = 半区画(境界の真ん中 → 隣の境界の真ん中)，大回り 90° は span = 1区画(区画の中心 → 斜め隣の中心) |
| `Slalom_ScaleToSpeed(p, v)` | 形を変えずに速さを v にする: k = v / v0 として ω × k，α × k²．曲率 κ = ω/v を保ち，角速度の台形を「進んだ距離に対して」同じ形にする．横加速度は v² で増える |
| `Slalom_SolveOmegaForSide(p, side)` | 大回り 180° 用．横にちょうど1区画移る最高角速度を二分法(30〜3,000dps を 30 回)で求める(最高角速度が大きいほど小さく回る) |
| `Slalom_Turn180Offsets(s, cell, &pre, &post)` | 大回り 180°: 一番奥まで進んだ所が1区画先になるよう pre = cell − forward_max，post = pre + forward(出発の高さへ戻る) |
| `Slalom_SlipError90(...)` | 滑りを入れて小回りを走らせ，出口のずれ(前後・横)を返す |
| `Slalom_SmallTurnOffsets(p)` | 小回りのオフセットを，滑りのモデルとスリップ以外の遅れで直して返す |
| `Slalom_FrontRefSum(pre_adj)` | 前壁補正の閾値(FL + FR)を，前のオフセットの調整分に合わせて計算する |

**滑り(スリップ角)のモデル**: 曲がると機体は外へずれ，出口の向きに遅れます．これを次のモデルで計算し，オフセットで打ち消します．

```
進む向き = 機体の向き − β
dβ/dt = (K × v[m/s] × ω[rad/s] − β) / C        (C = 0 なら β = K v ω)
```

```c
static void SlipTick(SlipSim *s, float om_dps, float h) {
    float target = s->K * (s->v * 1e-3f) * (om_dps * DEG_TO_RAD);
    if (s->C <= 0.0f) {
        s->beta = target;
    } else {
        s->beta += (1.0f - expf(-h / s->C)) * (target - s->beta);   // 1次遅れを厳密に1歩進める
    }
    s->th_deg += om_dps * h;
    float a = s->th_deg * DEG_TO_RAD - s->beta;
    s->x += s->v * h * cosf(a);
    s->y += s->v * h * sinf(a);
}

SlalomOffsets Slalom_SmallTurnOffsets(const SlalomParams *p) {
    SlalomShape sh = Slalom_ComputeShape(p);
    float pre0, post0;
    const float half = SECTION_MM * 0.5f; // 小回りは境界の真ん中 → 隣の境界の真ん中
    Slalom_Turn90Offsets(&sh, half, &pre0, &post0);

    // スリップ: 出口のずれを打ち消すように直す(前を伸ばすと出口の線が外へずれ、後ろを伸ばすと出口が先へ進む)
    float pre_adj = 0.0f, post_adj = 0.0f;
    for (int i = 0; i < 3; i++) {
        SlalomSlipError e = Slalom_SlipError90(p, half, pre0 + pre_adj, post0 + post_adj,
                                               SECTION_MM, SLALOM_SLIP_K, SLALOM_SLIP_C_S);
        pre_adj -= e.lat_final_mm;
        post_adj -= e.along_mm;
    }
    post_adj += SLALOM_EXTRA_LAG_MM;   // スリップ以外の遅れ(速さによらず一定)
    pre_adj += SLALOM_PRE_ADJ_MM;      // 手で足す分(ふつうは 0)
    post_adj += SLALOM_POST_ADJ_MM;

    SlalomOffsets o = { pre0 + pre_adj, post0 + post_adj, pre_adj, post_adj };
    return o;
}

float Slalom_FrontRefSum(float pre_adj_mm) {
    return SLALOM_FRONT_REF_SUM_AT_PRE0 + SLALOM_FRONT_SUM_PER_MM * pre_adj_mm;
}
```

- 外へのずれ(横)は前のオフセットで，出口の向きの遅れ(前後)は後ろのオフセットで直します．3回くり返して合わせます(turn_sim の ADJ の提案と同じ計算)．
- `SLALOM_SLIP_K` = 0.0219，`SLALOM_SLIP_C_S` = 0.02s，`SLALOM_EXTRA_LAG_MM` = 7.5mm(原因は未確認．300〜600mm/s のログで速さによらずほぼ一定だった)．
- 速さごとの調整値は持たず，このモデルから選んだ速さに合わせて計算します．

小回りの値(計算．`SLALOM_*` を 500mm/s・450dps・8,000dps² とし，`Slalom_ScaleToSpeed` で各速さにしたもの):

| 速さ [mm/s] | ω [dps] | α [dps²] | 曲がる時間 [s] | 形の pre / post [mm] | 調整 pre / post [mm] | 使う pre / post [mm] | 前壁の閾値 | 横加速度 |
|---|---|---|---|---|---|---|---|---|
| 300 | 270 | 2,880 | 0.427 | 12.07 / 11.51 | −2.11 / +9.33 | 9.97 / 20.83 | 390.5 | 0.14G |
| 400 | 360 | 5,120 | 0.320 | 12.18 / 11.51 | −3.80 / +10.68 | 8.38 / 22.19 | 382.9 | 0.26G |
| 500 | 450 | 8,000 | 0.256 | 12.28 / 11.41 | −6.00 / +12.40 | 6.28 / 23.81 | 373.0 | 0.40G |
| 600 | 540 | 11,520 | 0.214 | 12.35 / 10.91 | −8.70 / +14.48 | 3.65 / 25.39 | 360.8 | 0.58G |
| 700 | 630 | 15,680 | 0.184 | 12.44 / 10.41 | −11.88 / +16.93 | 0.55 / 27.34 | 346.5 | 0.78G |
| 800 | 720 | 20,480 | 0.160 | 12.58 / 11.11 | −21.50 / +19.76 | −8.92 / 30.87 | 303.2 | 1.03G |
| 900 | 810 | 25,920 | 0.143 | 12.67 / 10.31 | −33.61 / +23.02 | −20.94 / 33.33 | 248.8 | 1.30G |

曲がる間の道のりはどの速さでも約 128mm で，形(オフセット)はほぼ同じです(1ms の刻みの分だけ変わる)．
800mm/s 以上では前のオフセットが負になります(境界より手前で曲がり始める)．探索で選べるスラロームの速さは 700mm/s までです．

大回り(計算): 90° は 600mm/s・230dps・3,000dps² で pre 7.55 / post 6.35mm，曲がる時間 0.468s，横加速度 0.25G．
180° は 500mm/s・3,000dps² で，横に1区画移る ω は 323.3dps，pre 65.02 / post 63.81mm，0.665s，0.29G．

### 5.6 `wall_sense.c`: 壁の判定

```c
typedef struct { uint16_t l; uint16_t fl; uint16_t fr; uint16_t r; } WallSensorValues;

WallObservation WallSense_Judge(WallSensorValues v) {
    WallObservation obs;
    obs.left = v.l > WALL_TH_L;                                // 180
    obs.right = v.r > WALL_TH_R;                               // 150
    obs.front = (uint32_t)v.fl + v.fr > WALL_TH_FRONT_SUM;     // 150
    return obs;
}
```

- しきい値は，境界に止めて測った「壁なしの最大」と「壁ありの最小」の真ん中です(`params.h` のコメント)．
- 前の壁は FL + FR の合計で見ます．FR は壁があっても小さく出ることがあり，機体が少し斜めでも合計はあまり変わらないためです．
  `WALL_TH_FRONT_SUM` は 2026-10-10 に 220 → 150 にしました．走りながら読んだ 1,863 回で，本当は壁があるのに 160〜219 に弱く見えたものが 12 回あり，220 では見落として前の壁に当たったためです．
- 結果の `WallObservation`(前・右・左．機体の向きから見たもの)は，そのまま迷路の判断(`SearchPlanner_Step`)に渡せます．

### 5.7 `command.c`: 走りの指令(アクションコマンド)

探索の判断(logic)と，実際の動き(app)の間を結ぶ「指令」です．

```c
typedef enum {
    ACTION_STOP = 0,   // 止まる(経路の終わり・ゴールやスタートに着いた)
    ACTION_FORWARD,    // 向きを変えずに cells 区画進む
    ACTION_TURN_RIGHT, // 右へ90°向きを変えて、隣の区画へ進む
    ACTION_TURN_LEFT,  // 左へ90°向きを変えて、隣の区画へ進む
    ACTION_TURN_BACK,  // 180°向きを変えて、後ろの区画へ進む
} ActionType;

typedef struct {
    uint8_t type;  // ActionType(enum のままだと 4 バイトになるので uint8_t)
    uint8_t cells; // 進む区画数(FORWARDは1以上、旋回は1、STOPは0)
} Action;

#define COMMAND_LIST_MAX (MAZE_SIZE * MAZE_SIZE + 1)
typedef struct { Action items[COMMAND_LIST_MAX]; uint16_t count; } CommandList;
```

- どの指令も「今いる区画から，隣(FORWARD は cells 先)の区画へ移る」単位です．
- **その場で回るか(超信地旋回)，曲がりながら進むか(スラローム)は，実行する側が決めます**．判断の側は知りません．
  そのため，同じ判断を実機(app 層)とシミュレータ(maze_sim は座標を動かすだけ)の両方で使えます．スラロームを足したときも，判断のコードは変えていません．
- `CommandList_Push(list, a, merge_forward)` は，続く FORWARD を1つにまとめられます(最短走行の経路)．
- `Action_Move(quarter_cw)`: 向きの変わり(時計回りに 90° 単位)から指令を作ります(0 → FORWARD，1 → RIGHT，2 → BACK，3 → LEFT)．`Action_QuarterTurns` はその逆です．

### 5.8 `maze/`: 迷路

#### 5.8.1 `maze_types.h`: 座標と向き

- 座標: 区画 (x, y)．スタート区画が (0, 0)，x が東，y が北．スタートでは北を向く(BlueEyes と同じ)．
- 向き: 北 0 → 東 1 → 南 2 → 西 3(時計回りに +1)．`Dir_Turn(d, q)` は `(d + q) & 3`．
- `MazePos_Step(p, d, &out)`: d の向きに1区画進む．迷路の外に出るなら false．
- **Dijkstra のノード**: (区画, 向き) を1つの番号にする: `(y × 16 + x) × 4 + d`．16 × 16 × 4 = 1,024 個．
- **ノードの状態 `MazeNodeState`(2 バイト)**:

  ```c
  #define MAZE_COST_BITS 13
  #define MAZE_COST_INF  ((1u << MAZE_COST_BITS) - 1u) // 8191: 行けない
  typedef union {
      uint16_t raw;
      struct {
          uint16_t cost     : MAZE_COST_BITS; // ゴールまでの最小コスト
          uint16_t next_dir : 2;              // ゴールへ向かう次の向き(Direction)
          uint16_t has_next : 1;              // next_dirが有効
      } f;
  } MazeNodeState;
  ```

  次の状態は「`next_dir` の向きの隣の区画に，向き `next_dir` で入った状態」と決まるので，ノードの番号(10bit)ではなく向き(2bit)だけを持てば足ります．1,024 ノードで 2KB です．

#### 5.8.2 `wall_map.c`: 壁の地図

1区画1バイトで，BlueEyes の `maze_wall` と同じビットの並びです．

```
bit:   7   6   5   4  |  3   2   1   0
       北  東  南  西  |  北  東  南  西
       ─ 上位 4bit ─   |  ─ 下位 4bit ─
       最短走行用        |  探索用
       未知 = 壁あり     |  未知 = 壁なし
```

- 見た壁は上下の両方を同じ値にします．そのため「下位 0・上位 1」の壁だけが未知です．
- 隣り合う区画の同じ壁は，いつも両方の区画でそろえます(`WallMap_SetWall`)．
- 外周の壁は，センサーが「ない」と言っても消しません(迷路の外へ出ないように)．

```c
#define WALL_BIT(d) ((uint8_t)(0x08u >> (d)))   // 北 0x8、東 0x4、南 0x2、西 0x1

void WallMap_Init(WallMap *map) {               // 全部の区画を 0xF0(4方向とも未知)にし、外周を壁ありに
    ...
}
bool WallMap_HasWall(const WallMap *map, MazePos p, Direction d, WallView view) {
    uint8_t bit = WALL_BIT(d);
    if (view == WALL_VIEW_KNOWN) bit = (uint8_t)(bit << 4);
    return (map->cell[p.y][p.x] & bit) != 0;
}
bool WallMap_IsCellKnown(const WallMap *map, MazePos p) {
    // 未知の壁は「下位0・上位1」。そうなっているビットが1つもなければ全部既知
    uint8_t c = map->cell[p.y][p.x];
    uint8_t unknown = (uint8_t)((c >> 4) & (uint8_t)~c & 0x0Fu);
    return unknown == 0;
}
void WallMap_Observe(WallMap *map, MazePos p, Direction heading, WallObservation obs) {
    WallMap_SetWall(map, p, heading, obs.front);
    WallMap_SetWall(map, p, Dir_Turn(heading, 1), obs.right);
    WallMap_SetWall(map, p, Dir_Turn(heading, -1), obs.left);
}
```

**2つの見方** `WallView`:

| 見方 | 未知の壁 | 使う所 | 理由 |
|---|---|---|---|
| `WALL_VIEW_SEARCH`(下位) | 「ない」 | 探索 | まだ見ていない道も通れるものとして計算する(見に行く) |
| `WALL_VIEW_KNOWN`(上位) | 「ある」 | 最短走行 | 確かめた道だけを通る |

地図の型は `typedef struct { uint8_t cell[16][16]; } WallMap;`(256 バイト)．これがそのまま flash に残され(4.9)，ログのイベント `MAP_CELLS` にも入ります(10.3)．

#### 5.8.3 `step_map.c`: 足立法の歩数マップ

ゴールを 0 とし，壁のない隣へ 1 ずつ増やした歩数を全区画に書きます(幅優先探索．BlueEyes は歩数ごとに全区画を見直していた)．
次の向きは，歩数が1小さい隣で，候補が複数あれば「前 → 右 → 左 → 後ろ」の順に選びます．向きや曲がる回数は考えません．
キュー(256 区画分の 512 バイト)はファイルの `static` に1つだけあります．

#### 5.8.4 `priority_queue.c` と `bucket_queue.c`: Dijkstra のキュー

| キュー | 仕組み | 大きさ | 使える条件 |
|---|---|---|---|
| `PriorityQueue` | 二分ヒープ．各ノードがヒープのどこにあるか(`pos`)を覚え，コストが下がったらその場で位置を直す(decrease-key) | 約 4KB | いつでも |
| `BucketQueue` | Dial の方法．コストを 64 で割った余りの箱に，双方向のリストでつなぐ．取り出すときは今のコストの箱から順に空でない箱を探すだけ | 約 5KB | 1区画で増えるコストの最大が 63 以下 |

- BlueEyes は同じノードを何度も積む方式で，キューが満杯になると捨てていました．yuho は「同じノードは1つしか入らない」ので，ノードの数の大きさで必ず足ります．
- バケツのキューは並べ直しがないので速く，境界での計算の時間を減らしました(3.6)．`dijkstra.c` は2つを同じ場所に重ねて(`union`)置き，コストがバケツに収まるときはバケツを使います．
  `params.h` の既定のコスト(直進 1 + 既知の区画 3 + 180° 50 = 54 ≤ 63)がバケツに収まることを `_Static_assert` で確かめています．

#### 5.8.5 `dijkstra.c`: 向き付きの Dijkstra

ノードは「区画 p に向き d で入った状態」で，そこからゴールまでの最小コストを，**ゴール側から逆向きに**広げて求めます．
機体の今の向きも含めて計算するので，曲がる回数の少ない経路を選べます(BlueEyes の `dijkstra_multi_goal` と同じ考え)．

1区画進むときのコスト:

```
直進 S  ＋  (向きを変えたら) 90°: T90 / 180°: T180  ＋  (入る区画の壁が4方向とも分かっていれば) K
```

| `MazeCost` | 既定(`params.h`) | 意味 |
|---|---|---|
| `straight` | 1(`MAZE_COST_STRAIGHT`) | 1区画進む |
| `turn90` | 7(`MAZE_COST_TURN90`) | 90° 向きを変える |
| `turn180` | 50(`MAZE_COST_TURN180`) | 180° 向きを変える |
| `known_cell` | 0(行き・最短走行)/ 3(帰り．`MAZE_COST_KNOWN_CELL_RETURN`) | 帰りに既知の区画へ入るとき上乗せ．まだ見ていない区画を通って帰り，最短経路の候補を増やす |

```c
static void Compute(MazeSolver *s, const WallMap *map, WallView view, const MazeCost *cost,
                    const MazePos *goals, uint8_t goal_count, uint16_t stop) {
    ...(全ノードを「行けない」にし、キューを空に)
    // ゴールの区画は、どの向きで入ってもコスト0
    for (uint8_t i = 0; i < goal_count; i++)
        for (int d = 0; d < 4; d++) { s->node[MazeNode_Index(goals[i], d)].f.cost = 0; Q_PushOrUpdate(...); }

    while (!Q_IsEmpty()) {
        uint16_t u = Q_Pop();
        if (u == stop) break;              // ComputeFrom: 今いるノードのコストが決まったら止める
        MazePos c = MazeNode_Pos(u);
        Direction d = MazeNode_Dir(u);
        // uに入ってくるのは、後ろの区画pから向きdで進んできたとき
        MazePos p;
        if (!MazePos_Step(c, Dir_Opposite(d), &p)) continue;
        if (WallMap_HasWall(map, p, d, view)) continue;
        uint32_t enter = cost->straight;
        if (cost->known_cell > 0 && WallMap_IsCellKnown(map, c)) enter += cost->known_cell;
        // pにどの向きでいても、dへ向きを変えて1区画進めばuになる
        for (int pd = 0; pd < 4; pd++) {
            uint32_t c_new = s->node[u].f.cost + enter + TurnCost(cost, pd, d);
            uint16_t v = MazeNode_Index(p, pd);
            if (c_new < s->node[v].f.cost) { ...(コストと next_dir = d を書いてキューへ) }
            else if (c_new == ... && TieRank(cost, pd, d) < TieRank(cost, pd, 今の next_dir)) {
                s->node[v].f.next_dir = d;   // 同じコスト: 決まりで選ぶ
            }
        }
    }
}
```

| 関数 | 中身 |
|---|---|
| `Dijkstra_Compute` | 全部のノードを計算する(最短走行・表示用) |
| `Dijkstra_ComputeFrom(..., from, heading)` | 今いるノードのコストが決まった所で止める．探索の1歩ごとの計算用．今いるノードから先(コストの小さいノード)の値は全部計算したときと同じになる |
| `Dijkstra_Cost`，`Dijkstra_NextDir` | ノードのコスト，次に進む向き |
| `Dijkstra_BuildRoute(s, start, heading, merge, &list)` | 次の向きをたどって `Action` の列にする．最後は `ACTION_STOP` |

- **同じコストの向きの選び方を決めておく**(`TieRank` = 曲がりの小ささ × 4 + 向きの番号): こうすると，結果がキューから取り出す順によらず，ヒープでもバケツでも同じになります．
- **途中で止める理由**: 探索で要るのは「今いるノードの次の向き」だけです．Dijkstra はコストの小さい順にノードを決めていくので，今いるノードを取り出した時点で，そこからゴールまでの経路はすべて決まっています．
- コストは 13bit(8,190 まで)で持つので，`MAZE_COST_FITS` で「区画数 × (S + T90 + K) + 2 × T180 < 8,191」を確かめています．

#### 5.8.6 `search_planner.c`: 探索の判断

実行する側(実機の app 層・PC のシミュレータ)は，区画に入るたびに次をくり返します．

1. その区画で見えた壁を `WallObservation` にして `SearchPlanner_Step()` に渡す．
2. 返ってきた `Action` を実行する．

位置と向きはプランナーが自分で進めて覚えておきます．

```c
typedef struct {
    WallMap *map;      // 書き込む地図(呼び出し側が持つ)
    SearchAlgo algo;   // SEARCH_ALGO_DIJKSTRA / SEARCH_ALGO_ADACHI
    SearchPhase phase; // TO_GOAL / TO_START / DONE / FAILED / FULL
    MazePos start;
    Direction start_heading;
    MazePos goals[MAZE_GOAL_MAX];
    uint8_t goal_count;
    MazePos pos;       // 今いる区画
    Direction heading; // 今の向き
    MazeCost cost_to_goal;  // 既定: MazeCost_Default()
    MazeCost cost_to_start; // 既定: + known_cell = MAZE_COST_KNOWN_CELL_RETURN
    // 全面探索の最短経路の候補と行き先
    uint8_t full_route[MAZE_CELL_COUNT];
    uint16_t full_route_len;
    bool full_route_valid;
    MazePos full_targets[SEARCH_FULL_TARGET_MAX];
    uint8_t full_target_count;
    // 経路計算の結果(使うのは algo で選んだ方だけなので重ねる。2KB)
    union { MazeSolver solver; StepMap step; } work;
} SearchPlanner;

Action SearchPlanner_Step(SearchPlanner *sp, WallObservation obs) {
    if (sp->phase == SEARCH_PHASE_DONE || sp->phase == SEARCH_PHASE_FAILED) return kStop;

    WallMap_Observe(sp->map, sp->pos, sp->heading, obs);

    if (sp->phase == SEARCH_PHASE_FULL) {      // 全面探索: 行き先がなくなったら、止まらずにスタートへ
        if (!FullUpdateTargets(sp)) { sp->phase = SEARCH_PHASE_FAILED; return kStop; }
        if (sp->full_target_count == 0) sp->phase = SEARCH_PHASE_TO_START;
    }
    if (sp->phase == SEARCH_PHASE_TO_GOAL && MazePos_InList(sp->pos, sp->goals, sp->goal_count)) {
        sp->phase = SEARCH_PHASE_TO_START;     // ゴールに着いた(次の呼び出しから戻り始める)
        return kStop;
    }
    if (sp->phase == SEARCH_PHASE_TO_START && MazePos_Equal(sp->pos, sp->start)) {
        sp->phase = SEARCH_PHASE_DONE;
        return kStop;
    }

    Direction next;
    bool ok;
    if (sp->phase == SEARCH_PHASE_TO_GOAL)   ok = NextDir(sp, sp->goals, sp->goal_count, &sp->cost_to_goal, &next);
    else if (sp->phase == SEARCH_PHASE_FULL) ok = NextDir(sp, sp->full_targets, sp->full_target_count, &sp->cost_to_goal, &next);
    else                                     ok = NextDir(sp, &sp->start, 1, &sp->cost_to_start, &next);
    if (!ok) { sp->phase = SEARCH_PHASE_FAILED; return kStop; }

    Action a = Action_Move((int)next - (int)sp->heading);
    sp->heading = next;
    MazePos_Step(sp->pos, next, &sp->pos);   // 未知の壁は「ない」とみなした地図で選んだ向きなので、必ず進める
    return a;
}
```

`NextDir` は，足立法なら歩数マップを作って次の向きを選び，Dijkstra なら `Dijkstra_ComputeFrom` で今いるノードまで計算して次の向きを選びます．どちらも `WALL_VIEW_SEARCH`(未知 = 壁なし)の見方です．

**段階(`SearchPhase`)**:

```
         ┌────────── 往復・片道 ──────────┐
 Init ──►│ TO_GOAL ──(ゴールで STOP)──► TO_START ──(スタートで STOP)──► DONE
         └────────────────────────────────┘
 StartFull ──► FULL ──(最短経路が決まった．止まらない)──► TO_START ──► DONE
 どこでも: 行けない ──► FAILED(STOP)
```

**全面探索(`SearchPlanner_StartFull`)**: 最短経路になりうる区画だけを回り，最短経路が決まったらスタートへ戻ります．

1. 未知の壁は「ない」とみなした地図で，スタートからゴールまでの最短経路(最短走行と同じ既定のコスト)を求める．未知の壁を「ない」とみなしているので，このコストは本当の最短のコストより大きくなりません(下限)．
2. その経路が横切る壁のうち，まだ分かっていない壁の両側の区画(見ていない区画)を行き先にして，一番近いものへ向かう．
3. 経路が横切る壁が全部分かったら，その経路は実際に通れて，コストは下限と同じなので，本当の最短経路です．そこで探索をやめてスタートへ戻ります(ゴールでは止まらない)．

見つかる壁は「ない」→「ある」に変わるだけなので，経路を計算し直すのは，経路が横切る壁が見つかったとき(`FullRouteBlocked`)だけで足ります．
同じコストの経路が他にあっても，そちらは見に行きません(最短走行が速くならないため)．行き先は最大 255 区画(`SEARCH_FULL_TARGET_MAX`．Dijkstra に渡す数が `uint8_t` のため)．

**既知の区間の先読み(`SearchPlanner_KnownRun`)**: 探索で「まっすぐ進む」と決まった直後に呼び，その先をプランナーの経路(Dijkstra の `next_dir`)でたどって，壁が全部分かっている区画が続く間の進む向きを返します．
目的地の区画・まだ分かっていない区画に入る所で止め，最後の2区画がまっすぐになるまで手前で切ります(大回りが区画の真ん中で終わると境界に戻れないため)．
app 層はこれを最短走行と同じ指令の列にして，まとめて速く走ります(6.5 の `TryKnownRun`)．

#### 5.8.7 `run_path.c`: 最短走行の指令と時間

探索の指令(`Action`)は「隣の区画へ移る」単位ですが，最短走行の指令は実際の動きの単位です．

```c
typedef enum {
    RUN_STOP = 0,     // 止まる(経路の終わり)
    RUN_STRAIGHT,     // halves × 半区画 まっすぐ進む
    RUN_SMALL90_R, RUN_SMALL90_L,     // 小回り 90°
    RUN_LARGE90_R, RUN_LARGE90_L,     // 大回り 90°
    RUN_LARGE180_R, RUN_LARGE180_L,   // 大回り 180°
    RUN_TYPE_COUNT,
} RunType;

typedef struct { uint8_t type; uint8_t halves; } RunCommand;   // 2 バイト
```

| 指令 | 区画ごとの曲がり方 | 動き |
|---|---|---|
| `SMALL90` | R | 境界 → 同じ区画の横の境界(探索と同じ小回り) |
| `LARGE90` | 0 R 0 | 区画 A の中心 → C の中心(半径1区画の 90°) |
| `LARGE180` | 0 R R 0 | 区画 A の中心 → 隣の列の D の中心(柱を回る U ターン) |

- 位置の基準は「区画の境界の真ん中」か「区画の中心」です．直進は半区画単位で持ちます(中心 → 境界が 1，境界 → 次の境界が 2)．
- 大回りは「半区画・曲がる区画・半区画」を1つの指令にしたものです．残りの半区画は前後の直進に入ります(例: 1区画直進 → 0 R 0 → 1区画直進 は `STRAIGHT 3, LARGE90_R, STRAIGHT 3`)．大回りどうしは区画を半分ずつ使い合って直接つながれます．

**`RunPath_FromRoute`**: 区画の経路(`Dijkstra_BuildRoute` の結果)を最短走行の指令に置き換えます．

1. 経路を1区画ずつの曲がり方(0，右 +1，左 −1)の並び `s_turn[]` に広げる．
2. `BuildRun`: 前から順に「0 R R 0」→ 大回り 180°，「0 R 0」→ 大回り 90° の形を探して置き換え，それ以外は直進(2 halves)か小回りにする．スタートの中心 → 境界(1 half)で始め，最後の境界 → ゴールの中心(1 half)と `RUN_STOP` で終わる．
3. 時間を見積もり(`RunList_EstimateTime`)，加速度が足りない所(スタート直後・ゴール直前・速さの違う旋回の間など)があれば，そこの大回りを1段下げて(180 → 90 → 小回り)作り直す(`Demote`)．1回で1つの区画が1段下がるので，2 × 区画数 回で必ず終わる．

**時間の見積もり**: 実機の走り方(app 層の `RunList_Drive`)に合わせて数えます．

- 旋回の時間は，曲線の部分(旋回の長さ − 前後のオフセット)を旋回の速さで走る時間(`RunProfile_CurveTime`)．
- 直進の時間は，隣の旋回のオフセットを旋回の速さのまま走る時間 + 間の直進を台形で走る時間(`RunProfile_LinkedStraightTime`)．
- 旋回どうしが直接つながるときは，前の旋回の後ろのオフセット + 次の前のオフセットの中で速さを変える．
- 台形の時間 `RunProfile_StraightTime`: 加速度 a と減速度 d を別にした三角形の頂点 `v_peak = sqrt((2·dist + v_in²/a + v_out²/d) / (1/a + 1/d))` を求め，`vmax` を超えるなら台形にする．

**`RunProfile_ForSpeeds(vmax, accel, small_v, turns)`**: 走る前に選んだ速さから，旋回3種の形(速さ・角速度・角加速度・前後のオフセット．`RunTurnSpec`)と，経路の計算に使う `RunProfile` を作ります．
小回りは探索と同じ形を `small_v` にし(`Slalom_ScaleToSpeed`，`Slalom_SmallTurnOffsets`)，大回りは `FAST_LARGE*` の値です．旋回の長さは「前のオフセット + 曲がる道のり(速さ × 曲がる時間) + 後ろのオフセット」です．
減速度は `accel` と `FAST_DECEL_MAX_MM_S2`(5,000)の小さい方にします(減速はタイヤが滑りやすいため)．
機体の最短走行と maze_sim が同じ関数を使います．

**`RunPath_FromKnownRun`**: 探索の既知の区間(`SearchPlanner_KnownRun` の結果)を，1つ手前の区画の真ん中からの経路として指令の列にし，最後の直進を半区画短くして「終わりの区画の入口の境界」で終わるようにします．

**`RunList_ToRoute`**: 逆に，最短走行の指令を区画の経路に戻します(maze_sim が本当の迷路で壁にぶつからないかを確かめるのに使う)．

#### 5.8.8 `time_dijkstra.c`: 走る時間で選ぶ最短経路

走る時間が最短になる最短走行の経路を求める Dijkstra です．**今のファームウェアの app 層からは呼んでいません**(機体の最短走行はコストの Dijkstra + `RunPath_FromRoute`)．maze_sim が「時間で選んだらどうなるか」を比べるために使います．

- ノード: (区画, 向き, 旋回の種類)．「これからその種類の旋回を始める位置」．小回りは「区画に入る境界」，大回りは「区画の中心」から始まる．3 種 × 1,024 = 3,072 ノード．
- 辺: 「旋回 1 つ + その後の直進 h 半区画(h ≥ 0)」．直進は台形で a の速さ → b の速さ．h = 0 は旋回どうしが直接つながる場合．
- 直進の時間の表 `s_straight_us[h][a][b]` を先に作り，ゴール側から逆向きに広げる．時間は µs の整数．
- スタートは区画の中心で静止，ゴールは最初に入ったゴールの区画の中心で静止．

#### 5.8.9 `maze_print.c`: 迷路を文字の絵にする

`MazePrint_Map(map, solver, robot, heading, goals, n)` は迷路を `printf` で文字の絵にします(北が上．既知の壁 `---` / `|`，未知の壁 ` . ` / `:`，機体の向き `^ > v <`，ゴール `G`，コスト)．
実機では UART に，PC では画面に出ます．探索が終わった後(`PrintResult`)と最短走行の準備(`PrepareFastRoute`)で使います．

### 5.9 logic 層と他の層のつながり

```
              app/control_loop.c (割り込み)           app/search_run.c (メイン)
                  │                                        │
   Odometry_Update│ Kinematics_RobotToWheel                │ SearchPlanner_Step / KnownRun
   VelocityPID_Update│ VelocityProfile_Step                │ Dijkstra_Compute / BuildRoute
   WallControl_Update│                                     │ RunPath_FromRoute / FromKnownRun / ForSpeeds
                  ▼                                        │ Slalom_* ， WallSense_Judge，MazePrint_Map
              logic/control，logic/state_estimation         ▼
                                                       logic/maze，logic/control/slalom.c

   PC: tools/maze_sim(logic/maze，command.c，slalom.c，velocity_profile.c)
       plant_sim(logic 全部 + app 全部)
```

- 割り込みから呼ぶ logic は，状態を引数の構造体に持つものだけです(`Odometry_t`，`VelocityPID`，`VelocityProfile`，`WallControl`)．
- 迷路の計算(`static` の作業領域を使うもの)はメインからだけ呼びます．
- logic の関数は，壁センサーの値もエンコーダの値も引数で受け取ります．そのため PC で同じ関数を「迷路のファイルから作った壁」で動かせます．

---

## 6. app 層(手順と状態の層)

`Core/Src/app/` と `Core/Inc/app/`．logic と interface をつなぎ，「いつ・何を・どの順で」するかを決めます．

| ファイル | 行数 | 役割 | 動く所 |
|---|---|---|---|
| `control_loop.c` | 645 | 制御の1周期(`App_ControlTick`)と，メインから動きを指令する関数(`App_*`) | 割り込み + メイン |
| `failsafe.c` | 138 | 異常を見つけて止め，止まったままにする | 割り込み + メイン |
| `logger.c` | 481 | ログ(RAM に貯める・SD へ流す・UART へ送る)とイベント | 割り込み + メイン |
| `log_event.h` | 91 | イベントの番号の表(PC もこのファイルを読む) | — |
| `run_log.c` | 47 | 探索などで使う「全部の列」のログの設定 | メイン |
| `mode_ui.c` | 462 | モードと値の選び方，手かざし，モードの呼び分け | メイン |
| `search_run.c` | 1,919 | 探索・最短走行・帰り道・自立賞(AUTO)・ログ取りの連続走行 | メイン |
| `straight_test.c`，`pivot_test.c`，`slalom_test.c`，`vel_pid_test.c`，`sensor_log.c`，`sensor_spin.c`，`party_mode.c`，`stream_test.c`，`led_test.c`，`test_mode.c`，`sd_dump.c` | 33〜332 | 試験のモード | メイン |
| `robot_state.h`，`drive_sequence.h`，`search_sequence.h` | 0〜23 | 中身のないヘッダ(include をまとめただけ．6.8) | — |

### 6.1 `control_loop.c`: 制御の心臓

このファイルは2つの顔を持ちます．

- **割り込みの側**: `App_ControlTick()` が 1ms ごとに，センサーを読み，目標を1歩進め，外側・内側のループを計算して PWM を出します．
- **メインの側**: `App_StartStraight()` などで動きを指令し，`App_IsMotionDone()` などで様子を見ます．

制御の考え方は 7 章で詳しく書くので，ここでは「どの変数が・どこにあって・誰が書くか」と「処理の順番」を書きます．

#### 6.1.1 変数

すべてファイルの `static` です．「書く」が割り込み(ISR)とメインの両方にまたがる変数は，8.2 の決まりで受け渡します．

| 変数 | 型 | 中身 | 書く | 読む |
|---|---|---|---|---|
| `s_odo` | `Odometry_t` | 自己位置(x，y，θ．車輪だけ) | ISR | メイン(`App_GetPose`) |
| `s_vpid` | `VelocityPID` | 車輪速度の PI(左右) | ISR | ISR |
| `s_actual` | `WheelVelocity` | 実際の車輪の速さ [mm/s] | ISR | ISR，メイン(`App_GetActualVelocity`) |
| `s_angle_axis_deg` | `float` | 迷路の軸の向き(目標の向きの元) | ISR | ISR |
| `s_wall_offset_deg` | `float` | 壁の制御のオフセット | ISR | ISR |
| `s_angle_ref_deg` | `float` | 目標の向き = 軸 + オフセット | ISR | ISR |
| `s_pos_ref_mm` | `float` | 目標の距離(目標の速さの積分) | ISR | メイン(`App_GetTargetDistance`) |
| `s_dist_mm` | `float` | 進んだ距離(左右の平均の積分) | ISR | ISR |
| `s_position_hold` | `volatile bool` | 位置の制御を効かせるか | メイン | ISR |
| `s_wall_push` | `volatile bool` | 尻当てで押し当てている | メイン | ISR |
| `s_wall` | `WallControl` | 壁の制御の状態 | ISR | ISR |
| `s_wall_ctrl_on` | `volatile bool` | 壁の制御を使うか | メイン | ISR |
| `s_wall_active` | `bool` | 前の tick で壁の制御を動かしていたか | ISR | ISR |
| `s_target_mm_s`，`s_target_acc` | `float` | 並進の目標の速さ・加速度 | ISR(プロファイル)，メイン(`App_SetTargetVelocity`) | ISR |
| `s_target_omega_dps`，`s_target_alpha_dps2` | `float` | 回転の目標の角速度・角加速度 | 同上 | ISR |
| `s_pwm` | `MotorPWM` | 最後に出した PWM | ISR | メイン |
| `s_profile` | `VelocityProfile` | 今の台形 | ISR | ISR |
| `s_profile_type`，`s_profile_sign` | `MotionType`，`float` | 直進・超信地・スラローム，向き(±1) | ISR | ISR |
| `s_profile_active`，`s_motion_done` | `volatile bool` | 台形を進めているか，動きが終わったか | ISR(メインも打ち切りで書く) | メイン |
| `s_pending`，`s_start_pending` | `MotionCommand`，`volatile bool` | メインからの次の動きと，その印 | メイン(印は最後に立てる) | ISR |
| `s_gyro_raw`，`s_gyro_z_dps`，`s_gyro_angle_deg` | | ジャイロの生の値，角速度，積分した向き | ISR | メイン |
| `s_gyro_angle_reset_req` | `volatile bool` | 向きを 0 にしてほしい | メイン(立てる)，ISR(下ろす) | ISR |
| `s_gyro_offset` | `GyroOffset` | ジャイロのゼロ点 | 起動時(メイン)，測り直し(ISR) | ISR |
| `s_gyro_cal_ticks_left`，`s_gyro_cal_sum`，`s_gyro_cal_count` | | ゼロ点の測り直しの残りと合計 | メイン(始める)，ISR(足し込む) | ISR，メイン |
| `s_dbg` | `ControlDebug` | ログ・表示用の値(27 個) | ISR | `logger.c`(割り込み)，メイン |
| `s_enabled` | `volatile bool` | 制御が有効か | メイン，ISR(フェイルセーフで下ろす) | ISR |
| `s_prev_enabled` | `bool` | 前の tick で有効だったか(有効になった瞬間を見る) | ISR | ISR |
| `s_edge_l`，`s_edge_r` | `EdgeTrack` | 壁切れを探す状態(左右) | ISR | ISR |
| `s_edge_seq`，`s_edge_side`，`s_edge_pos_ref` | `volatile` | 見つけた壁切れの数・側・そのときの目標の距離 | ISR | メイン(`App_GetWallEdge`) |

`ControlDebug`(`control_loop.h`)はログの列の元です．`Logger_AddField` に各メンバの番地を渡すと，割り込みが毎回その値を写します(6.3)．

```c
typedef struct {
    float target_mm_s; float target_acc; float pos_ref; float dist_mm; float pos_corr; float x_mm;
    float vl, vr;  float vl_ref, vr_ref;  float pwm_l, pwm_r;  float ff_l, ff_r;  float i_l, i_r;
    float vbat;
    float target_omega_dps; float gyro_z_dps; float angle_deg; float angle_ref_deg; float ang_corr_dps;
    float ad_l, ad_fl, ad_fr, ad_r;
    float wall_offset_deg;
} ControlDebug;
```

#### 6.1.2 メインから呼ぶ関数(API)

| 関数 | 中身 |
|---|---|
| `App_ControlLoop_Init()` | オドメトリ・PI・フェイルセーフの初期化，ジャイロのゼロ点を写す(起動時に1回) |
| `App_ControlLoop_SetEnabled(bool)` | 制御の有効・無効．有効: STBY を High → フラグ．無効: フラグ → `Motor_Stop` → STBY を Low．フェイルセーフ中は有効にできない |
| `App_StartStraight(dist, v_max, v_end, accel)` | 台形で直進(dist が負なら後ろへ)．今の速さから始める |
| `App_StartStraightAD(..., accel, decel)` | 減速度だけ別にした直進(最短走行) |
| `App_StartPivot(angle, omega, alpha)` | 超信地旋回(正 = 反時計回り)．止まって終わる |
| `App_StartSlalom(angle, omega, alpha)` | スラローム．並進の目標の速さはそのまま保つ |
| `App_SetTargetVelocity(v)` | 目標の速さを直接与える(台形を打ち切る．加速度 0 扱い)．試験と尻当て・止めるときに使う |
| `App_IsMotionDone()` | 動きが終わったか(指令がまだ取り込まれていなければ false) |
| `App_GetTargetDistance()` | 目標の距離 `s_pos_ref_mm`．探索が境界・真ん中に着いたかを見るのに使う |
| `App_GetWallEdge(&side, &pos)` | 最後の壁切れ．戻り値は見つけた数(増えたら新しい壁切れ) |
| `App_SetPositionHold(bool)` | 位置の制御を効かせるか(既定 true) |
| `App_SetWallPush(bool)` | 尻当て中: 向きと位置の補正を止め，PI の出力を ±4V に絞る |
| `App_SetWallControl(bool)` | 壁の制御を使うか(既定 true．探索では境界から境界の直進だけで使う) |
| `App_RecalibrateGyroZ(ms)` | ジャイロの Z のゼロ点を，割り込みの中で ms 平均して測り直す(待つ) |
| `App_ResetGyroAngle()` | ジャイロの積分の向きを 0 にする(割り込みが 0 にするまで待つ．最大 10ms) |
| `App_GetPose`，`App_GetActualVelocity`，`App_GetMotorPWM`，`App_GetGyroRaw`，`App_GetGyroZ_dps`，`App_GetGyroAngle_deg`，`App_GetControlDebug` | 割り込みが最後に計算した値を返す(表示・ログ用) |

動きの指令は「パラメータを書いてから，最後にフラグを立てる」形です．

```c
void App_StartStraightAD(float distance_mm, float v_max, float v_end, float accel, float decel) {
    s_pending.type = MOTION_STRAIGHT;
    s_pending.distance = fabsf(distance_mm);
    s_pending.v_max = v_max;
    s_pending.v_end = v_end;
    s_pending.accel = accel;
    s_pending.decel = decel;
    s_pending.sign = (distance_mm >= 0.0f) ? 1.0f : -1.0f;
    s_motion_done = false;
    s_start_pending = true; // 最後に立てる
    Logger_Event(LOG_EV_STRAIGHT, distance_mm, v_max, v_end, accel, decel);
}
```

フラグを先に立てると，パラメータを書いている途中で割り込みが取り込んでしまうことがあるためです．
割り込みは次の tick の始めに `s_start_pending` を見て，`s_pending` を台形に取り込みます(`UpdateProfile`)．

#### 6.1.3 `UpdateProfile`: 指令の取り込みと台形の1歩

```c
static void UpdateProfile(void) {
    if (s_start_pending) {
        s_profile_type = s_pending.type;
        s_profile_sign = s_pending.sign;
        float v_start = 0.0f;
        if (s_profile_type == MOTION_STRAIGHT) {
            // 走りながら次の直進へつなげられるように(同じ向きに動いているときだけ今の速さから)
            v_start = s_profile_sign * s_target_mm_s;
            if (v_start < 0.0f) v_start = 0.0f;
            s_target_omega_dps = 0.0f;
            s_target_alpha_dps2 = 0.0f;
        } else if (s_profile_type == MOTION_PIVOT) {
            s_target_mm_s = 0.0f;        // 超信地旋回はその場で回る
            s_target_acc = 0.0f;
        } else {
            s_target_acc = 0.0f;         // スラロームは今の並進の速さのまま曲がる
        }
        VelocityProfile_StartAD(&s_profile, s_pending.distance, v_start,
                                s_pending.v_max, s_pending.v_end, s_pending.accel, s_pending.decel);
        s_profile_active = true;
        s_start_pending = false;
    }
    if (!s_profile_active || !s_enabled) return;   // 制御が無効の間は進めない

    VelocityProfile_Step(&s_profile, CONTROL_DT_S);
    if (s_profile_type == MOTION_STRAIGHT) {
        s_target_mm_s = s_profile_sign * s_profile.v;
        s_target_acc = s_profile_sign * s_profile.a;
    } else {
        s_target_omega_dps = s_profile_sign * s_profile.v;
        s_target_alpha_dps2 = s_profile_sign * s_profile.a;
    }
    if (s_profile.done) {
        s_profile_active = false;
        s_target_acc = 0.0f;
        s_target_alpha_dps2 = 0.0f;
        if (s_profile_type != MOTION_STRAIGHT) s_target_omega_dps = 0.0f;
        s_motion_done = true;
        Logger_Event(LOG_EV_MOTION_DONE, (float)s_profile_type, 0.0f, 0.0f, 0.0f, 0.0f);
    }
}
```

| 動き | 台形が作る値 | そのまま保つ値 | 終わった後 |
|---|---|---|---|
| 直進 | 並進の速さ・加速度 | (回転は 0) | 並進の速さは `v_end` のまま(0 なら止まる) |
| 超信地旋回 | 角速度・角加速度 | (並進は 0) | 角速度 0 |
| スラローム | 角速度・角加速度 | **並進の速さ**(指令の前の値) | 角速度 0．並進の速さはそのまま |

直進が終わった後も並進の速さは `v_end` のまま残るので，次の指令(スラロームや次の直進)へ止まらずにつなげます．

#### 6.1.4 `App_ControlTick`: 1周期の順番

`control_loop.c:384`．割り込みから 1ms ごとに呼ばれます．

| 順 | 処理 | 中身 |
|---|---|---|
| 1 | エンコーダ | `Encoder_GetDeltaL/R` → `Odometry_Update` で車輪の速さ `s_actual` と自己位置 |
| 2 | ジャイロ | `ICM_ReadGyro`．測り直し中なら Z を足し込む．`s_gyro_z_dps = SIGN × (raw − offset) / 16.4`．向きのリセットの頼みがあれば 0 に．`s_gyro_angle_deg += ω × 0.001` |
| 3 | 指令と台形 | `UpdateProfile()`(6.1.3) |
| 4 | 目標の向き・距離 | 制御が有効なら，軸 += ω_ref·dt，目標の距離 += v_ref·dt，進んだ距離 += (v_L + v_R)/2·dt．無効なら軸を今の向きに，距離を 0 に合わせる．尻当て中は軸と目標の距離を今の値に合わせ続ける |
| 5 | 壁の制御 | 直進中(並進の目標 > 0，回転の目標 = 0)で使ってよいときだけ `WallControl_Update` → オフセットの目標．使った側が変わったらイベント `WALL_USE` |
| 6 | 壁切れ | 直進中に L・R が壁ありのしきい値を上から下へ切ったら，そのときの目標の距離を残す(`UpdateWallEdge`) |
| 7 | オフセットを近づける | オフセットを目標へ，1 tick あたり 90°/s × 1ms まで近づける．目標の向き = 軸 + オフセット |
| 8 | 位置のループ | `pos_corr = POSITION_KP × (s_pos_ref_mm − s_dist_mm)`(±200mm/s) |
| 9 | 角度のループ | `ang_corr = ANGLE_KP × 角度の誤差 + ANGULAR_KP × (ω_ref − ω)`(±6rad/s) |
| 10 | 車輪の目標 | `Kinematics_RobotToWheel(v_ref + pos_corr, ω_ref + ang_corr)`．FF 用に目標だけ(補正なし)の速度と加速度も同じように変換 |
| 11 | フェイルセーフ | `FailSafe_Update`(電池，速度の偏差，角速度)．電池のならした値を受け取る |
| 12 | ログ用の値 | `s_dbg` に書く(目標・実際・向き・壁センサーなど．制御が無効でも書く) |
| 13 | 止める判断 | フェイルセーフ中なら毎回モーターを止め直して指令を打ち切る．無効ならモーターを止めて戻る．有効になった瞬間なら PI をリセット |
| 14 | 車輪のループ | FF(摩擦・速さ・加速度．超信地旋回なら横の摩擦) + PI → 電圧 → duty → `Motor_Drive` |

各段の式と理由は 7 章に書きます．ここでは，特に順番に意味がある所を挙げます．

- **目標の向き・距離は「制御が有効になった時点」を 0 とする積分**です(4)．無効の間は今の向きに合わせ続けるので，有効にした瞬間に補正が跳びません．
- **フェイルセーフは毎 tick 調べ，発動したら毎 tick 止め直します**(11，13)．メインがうっかり有効にしても，次の tick で必ず止まります．指令は「終わった」扱いにして，メインの待ちを抜けさせます．
- **ログ用の値は止める判断の前に書く**(12)ので，制御が無効の間も実測(壁センサー・ジャイロ・電池)は記録されます．出力系(PWM・FF・I 項)だけ 0 にします(`ClearOutputDebug`)．

```c
    // 発動中は毎tick止め直す。メインが直前にSetEnabled(true)と競合して
    // STBYをHighにしていても、ここで必ずLowへ戻る。
    if (FailSafe_IsTripped()) {
        s_enabled = false;
        Motor_Stop();
        Motor_Disable();
        ClearOutputDebug();
        s_prev_enabled = false;
        // 走行中の指令も打ち切る(再開しないので、完了扱いにして待ちを抜けさせる)
        s_start_pending = false;
        s_profile_active = false;
        s_motion_done = true;
        s_target_mm_s = 0.0f;
        ...
        return;
    }
    if (!s_enabled) {
        Motor_Stop();
        ClearOutputDebug();
        s_prev_enabled = false;
        return;
    }
    if (!s_prev_enabled) {
        // 有効化の立ち上がり。無効中に溜まった積分項・前回偏差を捨てる。
        VelocityPID_Reset(&s_vpid);
        s_prev_enabled = true;
    }
```

#### 6.1.5 ジャイロのゼロ点の測り直しと向きのリセット

起動時のゼロ点だけでは，補正中に機体が動いた・その後に温度が変わった，などで数 °/s ずれ，向きの制御が機体を曲げてしまいます(2026-10-06 のログで −3〜−5.6°/s)．
そこで，走り出す直前(手を離してからの 1 秒の間)に，止まった状態で 0.5 秒測り直します(`GYRO_RECAL_MS`)．

ジャイロの SPI は割り込みが使っているので，メインは読みません．**割り込みの中で足し込んでもらいます**．

```c
float App_RecalibrateGyroZ(uint32_t ms) {               // メイン
    uint32_t ticks = (uint32_t)((float)ms / (CONTROL_DT_S * 1000.0f));
    if (ticks == 0) ticks = 1;
    s_gyro_cal_sum = 0.0f;
    s_gyro_cal_count = 0;
    s_gyro_cal_ticks_left = ticks; // 最後に書く(ここからISRが足し込み始める)
    uint32_t t0 = HAL_GetTick();
    while (s_gyro_cal_ticks_left > 0) {
        if (HAL_GetTick() - t0 > ms * 2u + 100u) { s_gyro_cal_ticks_left = 0; break; } // 割り込みが動いていない
        HAL_Delay(1);
    }
    return s_gyro_offset.z;
}

    // App_ControlTick の中(割り込み)
    s_gyro_raw = ICM_ReadGyro();
    if (s_gyro_cal_ticks_left > 0) {
        s_gyro_cal_sum += (float)s_gyro_raw.z;
        s_gyro_cal_count++;
        if (--s_gyro_cal_ticks_left == 0) {
            s_gyro_offset.z = s_gyro_cal_sum / (float)s_gyro_cal_count;
        }
    }
```

向きを 0 にするときも，メインは直接 0 を書かず「0 にしてほしい」というフラグを立て，割り込みが 0 にしてからフラグを下ろします(割り込みが足し込んでいる途中で 0 にされるのを防ぐ)．
走り出す前(制御が無効の間)に呼ぶので，有効にした時点で軸もそこにそろいます．スタートの向きを 0° にするのは，ログの向きを読みやすくするためです．

#### 6.1.6 壁切れを見つける

```c
typedef struct {
    bool above;          // しきい値より上(壁あり)
    float above_from;    // 壁ありになった目標の距離
} EdgeTrack;

// ISR から呼ぶ。直進していないときは追わない(見つけ直しになる)。
static void UpdateWallEdge(EdgeTrack *t, uint16_t value, uint16_t th, uint8_t side, bool moving) {
    if (!moving) { t->above = false; return; }
    if (value > th) {
        if (!t->above) { t->above = true; t->above_from = s_pos_ref_mm; }
        return;
    }
    if (t->above) {
        t->above = false;
        if (s_pos_ref_mm - t->above_from >= WALL_EDGE_MIN_WALL_MM) {   // 30mm 以上続いた壁だけ
            s_edge_side = side;
            s_edge_pos_ref = s_pos_ref_mm;
            s_edge_seq++; // 最後に進める(メインはこれが変わったら読む)
            Logger_Event(LOG_EV_WALL_EDGE, (float)side, s_pos_ref_mm, s_dist_mm, 0.0f, 0.0f);
        }
    }
}
```

割り込みは「壁あり → 壁なし」に変わった瞬間の目標の距離を残すだけです．それを使って位置を直すのはメイン(`search_run.c` の `EdgeCorr_Check`．7.7)です．
メインは `App_GetWallEdge` で，通し番号 `s_edge_seq` が読む前後で同じかを確かめて読みます(8.2)．

### 6.2 `failsafe.c`: 止めて，止まったままにする

| 原因 | 条件 | 続く時間 | 見るとき | LED(直結) |
|---|---|---|---|---|
| `FAILSAFE_LOW_VOLTAGE` | ならした電池の電圧 < 7.0V | 500ms | いつも(AUTO の間は見ない) | 右後ろ |
| `FAILSAFE_VELOCITY_DIVERGE` | 左右どちらかで，目標 − 実際 の大きさ > 500mm/s | 100ms | 制御が有効なとき | 右前 + 左 |
| `FAILSAFE_GYRO_DIVERGE` | 角速度の大きさ > 1,500°/s | 10ms | いつも | 右前 + 左 + 左前 |

```c
// 条件が成立している間カウントを進め、limit_msに達したらtrueを返す。
static bool Persist(uint16_t *counter_ms, bool cond, uint16_t limit_ms) {
    if (!cond) { *counter_ms = 0; return false; }
    if (*counter_ms < limit_ms) (*counter_ms)++;
    return *counter_ms >= limit_ms;
}

void FailSafe_Update(const FailSafeInput *in) {      // 割り込みから 1ms ごと
    // --- バッテリー電圧: IIRで平滑化してから判定 ---
    if (!s_vbat_initialized) { s_vbat_filtered = in->battery_v; s_vbat_initialized = true; }
    else s_vbat_filtered += BATTERY_IIR_ALPHA * (in->battery_v - s_vbat_filtered);

    if (s_cause != FAILSAFE_NONE) return; // ラッチ済み

    bool low_voltage = s_low_voltage_enabled && (s_vbat_filtered < FAILSAFE_LOW_VOLTAGE_V);
    if (Persist(&s_low_voltage_ms, low_voltage, FAILSAFE_LOW_VOLTAGE_MS)) { FailSafe_Trip(...); return; }
    ...(速度の偏差，角速度も同じ形)
}
```

- **「続けて○ms 成り立ったら」発動**: 加速した瞬間の電圧の落ち込みなど，一瞬のことでは止まりません．
- **一度発動したら戻らない(ラッチ)**: `FailSafe_Trip` は最初の原因だけを残し，リセットまで戻りません．割り込みが毎 tick モーターを止め直します(6.1.4)．
- **メインの側**: 待ちのループは `FailSafe_IsTripped()` を見て，発動していたら `FailSafe_Halt()` に入ります．原因を UART に出し続け，直結の LED で原因を点滅させます(250ms)．戻りません．
  探索の待ち(`CheckFailSafe`)は，その前に原因をイベントに残し，SD へ流しているログを閉じます．
- **電池の電圧のならし**も，ここで行います(IIR，係数 0.1，時定数 約 9.5ms)．制御の電圧 → duty の換算は，このならした値(`FailSafe_GetFilteredVoltage()`)を使います．
- **AUTO(自立賞)の間は電圧低下を見ない**(`FailSafe_SetLowVoltageEnabled(false)`)．止まったら終わりなので，走り続けることを選んだ設定です．速度の偏差と角速度は見ます．
- 変数: `s_cause`，`s_trip_value`(`volatile`．ISR が書いてメインが読む)，`s_vbat_filtered`，`s_vbat_initialized`，`s_low_voltage_ms`，`s_vel_err_ms`，`s_gyro_ms`(ISR だけ)，`s_low_voltage_enabled`(メインが書く)．

### 6.3 `logger.c`，`log_event.h`，`run_log.c`: ログ

divergence_v3(先輩の機体)のログの機能を C に移し，走りながら SD へ流す方式とイベントを足したものです．
形式の詳細は 10 章に書き，ここでは仕組みを書きます．

#### 6.3.1 列を登録する

ロガーは「列の名前」と「値の入っている変数の番地」の組を登録し，割り込みが1行ごとにその値を写します．

```c
typedef struct {
    const char *name;
    const volatile float *value;
} LoggerField;

static LoggerField s_fields[LOGGER_MAX_FIELDS];   // 40 列まで(time_s を含む)
static float s_buffer[LOGGER_BUFFER_SIZE] __attribute__((aligned(4)));   // 12,288 個 = 48KB

void Logger_Init(void);                          // 列を空にし、先頭に "time_s" を置く
bool Logger_AddField(const char *name, const volatile float *value);
void Logger_AddEventFields(void);                // "ev", "ev_a"〜"ev_e" の6列
```

使い方の例(`run_log.c`．探索・最短走行・PARTY・STREAM_TEST で共通の 34 列):

```c
void RunLog_Setup(const char *dir, const char *file, uint32_t decimation) {
    const ControlDebug *d = App_GetControlDebug();
    Logger_Init();
    Logger_SetDirName(dir);
    Logger_SetFileName(file);
    Logger_AddField("target", &d->target_mm_s);
    Logger_AddField("target_acc", &d->target_acc);
    ...(27 列)
    Logger_AddEventFields();
    Logger_SetDecimation(decimation);
}
```

値は全部 `float` です．変数の番地を渡すだけなので，ロガーは中身の意味を知りません．

#### 6.3.2 2つの記録の仕方

| | RAM に貯める | SD へ流す |
|---|---|---|
| 使う所 | 試験モード(STRAIGHT，PIVOT，SLALOM，VEL_PID，SENSOR_LOG) | 探索・最短走行・帰り道・PARTY・SENSOR_SPIN・STREAM_TEST |
| 長さ | 48KB に入るだけ(列が多いほど短い．`Logger_SetDuration` で間引きを自動で決める) | ボタンを押すまで(確保した 32MB．34 列・5ms で約 20 分) |
| 保存 | 走った後に SD へ1つのファイル(`Logger_SaveFile`，YLOG1)．ボタンで UART へ(`Logger_Dump`) | 走りながら SD へ(YLOG2) |
| 手順 | `Logger_Start` → … → `Logger_Stop` → `Logger_SaveFile` | `Logger_StreamBegin` → `Logger_Start` → 待ちのループで `Logger_StreamPoll` → `Logger_StreamEnd` |

**間引き**: `Logger_SetDecimation(n)` で n tick に1行．`Logger_SetDuration(ms)` は「少なくとも ms 記録できる」ように，`Logger_Start` のときに列の数から n を決めます．

```c
void Logger_Sample(void) {               // 割り込みから 1ms ごと
    if (s_state != LOGGER_RECORDING) return;
    uint32_t tick = s_tick_count++;
    if (tick % s_decimation != 0) return;   // 間引き
    s_time_s = (float)tick * CONTROL_DT_S;
    TakeEvent();                            // イベントを1つ取り出して ev〜ev_e 列へ
    if (s_stream) { SampleStream(); return; }
    if (s_sample_count >= s_max_samples) { s_full = true; s_state = LOGGER_STOPPED; return; }
    float *row = &s_buffer[s_sample_count * s_field_count];
    for (uint32_t i = 0; i < s_field_count; i++) row[i] = *s_fields[i].value;
    s_sample_count++;
}
```

#### 6.3.3 走りながら流す: ダブルバッファ

48KB のバッファを 24KB のブロック2つに分けて交互に使います．割り込みが片方に行を足し，いっぱいになったらもう片方へ移ります．メインはいっぱいになったブロックを SD へ送ります．

```
              割り込み(1行ずつ書く)                       メイン(Logger_StreamPoll)
                    │                                              │
                    ▼                                              ▼
 ┌─────────── ブロック 0(24KB)───────────┐   いっぱい   ┌────────────────────────┐
 │ YBLK │ 通し番号 │ 行数 │ 列数 │ 行 … 行 │ ──────────► │ SDCard_StreamWrite(DMA) │
 └──────────────────────────────────────────┘            └────────────────────────┘
 ┌─────────── ブロック 1(24KB)───────────┐   送り終わったら s_blk_full = false
 │ (その間，割り込みはこちらに書く)        │
 └──────────────────────────────────────────┘
```

```c
// 流す方式の1行(ISR)
static void SampleStream(void) {
    uint8_t a = s_blk_active;
    if (s_blk_full[a]) {
        uint8_t o = (uint8_t)(a ^ 1u);
        if (s_blk_full[o]) { // 両方いっぱい(SD が追いついていない)
            s_stream_dropped++;
            return;
        }
        s_blk_rows[o] = 0;
        s_blk_active = o;
        a = o;
    }
    float *row = BlockBase(a) + STREAM_BLOCK_HEAD + s_blk_rows[a] * s_field_count;
    for (uint32_t i = 0; i < s_field_count; i++) row[i] = *s_fields[i].value;
    if (++s_blk_rows[a] >= s_blk_max_rows) s_blk_full[a] = true;
}

void Logger_StreamPoll(void) {   // メインの待ちのループから何度も
    if (!s_stream) return;
    if (s_writing >= 0) {                                   // 送っている最中: 終わったかを見る
        uint32_t now = HAL_GetTick();
        if (now == s_last_poll_ms) return;                   // カードへの問い合わせは 1ms に1回まで
        s_last_poll_ms = now;
        int r = SDCard_StreamPoll();
        if (r == 1) return;
        if (r < 0) { s_stream_failed = true; s_writing = -1; return; }
        s_blk_full[s_writing] = false;                       // このブロックはまた ISR が使える
        ...(かかった時間の統計)
        s_blk_seq++;
        s_next_write = (uint8_t)(s_writing ^ 1);
        s_writing = -1;
    }
    if (s_stream_failed) return;
    uint8_t b = s_next_write;                                // 次のブロックがいっぱいなら送り出す
    if (!s_blk_full[b]) return;
    uint32_t offset = LOG_BIN_HEADER_BYTES + s_blk_seq * STREAM_BLOCK_BYTES;
    ...(確保した領域を超えたら失敗)
    uint32_t *head = (uint32_t *)BlockBase(b);
    head[0] = STREAM_BLOCK_MAGIC;   // "YBLK"
    head[1] = s_blk_seq;
    head[2] = s_blk_rows[b];
    head[3] = s_field_count;
    if (SDCard_StreamWrite(offset, head, STREAM_BLOCK_BYTES)) { s_writing = (int8_t)b; ... }
}
```

- **`s_blk_full` が「割り込みが書いてよいか」の印**です．送っている最中のブロックには割り込みは書きません．
- **両方いっぱいなら，その行は捨てて数えます**(割り込みの中では待てない)．数は `dropped` として表示され，ログの `time_s` の飛びで PC からも分かります．
- 34 列・5ms なら1ブロックは 180 行 ≒ 0.9 秒ぶん(計算)．SD が1ブロックの書き込みに 0.9 秒以上待たせて初めて行が欠けます．実測は平均 16〜30ms，最大 234ms で，十分に余裕があります(PARTY で 46〜134 秒走らせて欠けなし．`development_log.md` 5.17)．
- ブロックの頭に [`YBLK`，通し番号，行数，列数] を書くので，途中で電源が切れても，PC は通し番号が続いている所までを読めます．
- ファイルの先頭は列名を書いた後ろを空白で埋めて**ちょうど 512 バイト**にし，続くブロックがセクタの区切りから始まるようにします．
- 終わるとき(`Logger_StreamEnd`)は，途中までのブロックも送り，最大 3 秒待ってから，書いた所までに縮めて閉じます．

plant_sim(PC のシミュ)でこのダブルバッファを動かしたとき，「1ブロックの書き込みが記録の間隔(5ms)より早く終わると，割り込みが同じブロックに 181 行目を書く」という競合が見つかりました．
実機の書き込みは平均 16〜30ms なので普段は起きないはずで，「実機で起きるまで直さない」ことになっています(plant_sim の設計記録 8・9．シミュレータの記事も参照)．

#### 6.3.4 イベント

「境界で壁を読んだ」「スラロームを始めた」のような**出来事**を，ログの列として残します．

```c
void Logger_Event(uint16_t code, float a, float b, float c, float d, float e) {
    if (s_state != LOGGER_RECORDING) return;
    // メインからも ISR からも呼べるよう、入れる間だけ割り込みを止める
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t next = (s_ev_head + 1u) % EVENT_FIFO_SIZE;   // 32
    if (next == s_ev_tail) {
        s_ev_dropped++;                                     // いっぱい: 捨てて数える
    } else {
        float *ev = s_ev_fifo[s_ev_head];
        ev[0] = (float)code; ev[1] = a; ev[2] = b; ev[3] = c; ev[4] = d; ev[5] = e;
        s_ev_head = next;
    }
    __set_PRIMASK(primask);                                 // 元の状態に戻す
}

// ISR: 記録する行に、順番待ちのイベントを1つ入れる(なければ 0)
static void TakeEvent(void) {
    if (s_ev_tail != s_ev_head) {
        memcpy(s_ev_row, s_ev_fifo[s_ev_tail], sizeof(s_ev_row));
        s_ev_tail = (s_ev_tail + 1u) % EVENT_FIFO_SIZE;
    } else {
        memset(s_ev_row, 0, sizeof(s_ev_row));
    }
}
```

- 1行に入るのは1つだけです．同時に起きた出来事は，次の行から順に入ります(5ms ごとの記録なら 5ms ずつずれる)．順番待ちは 31 個まで．
- `__disable_irq()` の後に `__enable_irq()` ではなく **PRIMASK を保存して戻す**のは，割り込みの中(制御)から呼ばれたときに，割り込みを勝手に有効に戻さないためです．
- 番号と中身の名前は `log_event.h` の1か所で決めます．PC の `get_log.py` はこのファイルを読んで `STEP x=1 y=0 ...` のような文字にします(機体と PC で表を二重に持たない)．番号は増やすだけで，使っている番号は変えません(昔のログを読めるように)．
- 地図を残すとき(`LogMap`)のように続けてたくさん入れるときは，`Logger_EventQueued()` が `Logger_EventCapacity()` より小さくなるのを待ちながら入れます．

### 6.4 `mode_ui.c`: モードを選ぶ

#### 6.4.1 メニューの表

```c
static const RobotMode s_test_modes[] = {
    MODE_SENSOR, MODE_SENSOR_LOG, MODE_VEL_PID, MODE_STRAIGHT_TEST, MODE_PIVOT_TEST, MODE_SLALOM_TEST, MODE_LED_TEST, MODE_PARTY,
    MODE_LONG_LOG, MODE_SLALOM_SWEEP, MODE_STRAIGHT_SWEEP, MODE_SENSOR_SPIN, MODE_LED_ALL_ON,
};
static const RobotMode s_run_modes[] = { MODE_SEARCH, MODE_FAST_RUN, MODE_RUN_TEST, MODE_AUTONOMOUS };
static const RobotMode s_sd_modes[] = { MODE_SD_DUMP, MODE_SD_DUMP_ALL, MODE_STREAM_TEST };

typedef struct {
    const char *name;
    const RobotMode *modes;
    uint8_t count;
    const float *preset;  // NULL なら値を選ぶ
    uint8_t preset_count;
} ModeMenu;

static const ModeMenu s_menus[] = {
    { "RUN",  s_run_modes,  ... },
    { "TEST", s_test_modes, ... },
    { "SD",   s_sd_modes,   ... },
    { "STRAIGHT_SWEEP(v)",   s_straight_sweep_mode, 1u, s_preset_straight_v,   ... },   // ショートカット
    ...
};
```

- 一番上の階層は RUN / TEST / SD と，ログ取りのモードへのショートカット(4〜10 番)です．中のモードが1つだけの項目は，選んだ時点でそのモードに決まります．
- ショートカットには前もって決めた値(`params.h` の `SHORTCUT_*`)があり，そのモードで値を聞かれた所を，その値で埋めて飛ばします．
- 全体の木は [mode_tree.md](mode_tree.md) にあります．

#### 6.4.2 選び方

```c
// 右エンコーダの回転で 0〜count-1 を送り(start から始める)、ボタンで確定した番号を返す。
static uint8_t SelectIndex(uint8_t count, uint8_t start) {
    uint8_t index = start;
    float accumulated = 0.0f;
    uint16_t last = Encoder_GetCountR(); // ここから数える
    ShowItem(index);
    while (1) {
        if (Button_IsPressed()) {
            HAL_Delay(20);
            if (Button_IsPressed()) break;          // 20ms 後も押されていたら決定
        }
        uint16_t now = Encoder_GetCountR();
        int16_t delta_r = (int16_t)(now - last);   // 16bit の折り返しを使った差
        last = now;
        accumulated += (float)delta_r;
        while (accumulated >= MODE_SELECT_PULSES_PER_STEP) { ...(1つ進めて表示) }
        while (accumulated <= -MODE_SELECT_PULSES_PER_STEP) { ...(1つ戻して表示) }
        HAL_Delay(10);
    }
    WaitButtonRelease();   // 決定のボタンを離すまで待つ(次の画面が押されたままのボタンを拾わないように)
    return index;
}
```

- 1つ送るのは右タイヤ 1/4 周(`MODE_SELECT_PULSES_PER_STEP` = 13,233 パルス)です．
- エンコーダは `Encoder_GetCountR()`(カウンタの値を直接読む)で，ここで差を取ります．モードを決めた後は割り込みが `Encoder_GetDeltaR` で差を持っていくので，それを使うと回しても動かなかったためです．
- **表示**: モードを選ぶときは「n 番 = シフトレジスタの LED n と n+1 の2つ」(`ShowIndex`)，値を選ぶときは「n 番 = LED1〜n の棒グラフ」(`ShowValueIndex`)．1 番が一番遅い値です．UART にも名前と値を出します．

| 関数 | 中身 |
|---|---|
| `ModeUI_Select()` | 一番上の階層 → 中のモード，の順に選び，選んだモードを返す(`main.c` から1回) |
| `ModeUI_SelectValue(name, unit, values, count, def)` | 値の表から1つ選ぶ(1 番から)．ショートカットの値があればそれを使う |
| `ModeUI_SelectValueFrom(..., start, def)` | start 番目から始める(回さずに決めるとその値．最短走行の ACCEL で使う) |
| `ModeUI_Run(mode)` | モードの関数を呼び分ける(`switch`) |
| `ModeUI_WaitHandStart()` | FL > 350 が 50ms 続いたら「かざした」．左前の LED を点け，下がる(手を離す)まで待つ |
| `ModeUI_WaitHandStartOrClick()` | クリックなら true，手かざしなら false．走る前に設定をクリックで切り替え，手かざしで走り出すのに使う |
| `ModeUI_WaitClick()`，`ModeUI_WaitClickBlinking(leds)` | ボタンを待つ(チャタリング除去)．後者はその間 LED を 0.1 秒周期で点滅(エラー) |
| `ModeUI_SaveLogToSD()` | RAM のログを SD に保存し，成功なら直結の LED を 0.5 秒全部点ける |
| `ModeUI_ShowBattery(vbat, ms)` | 7.0〜8.4V を LED1〜7 の棒グラフで出す |

- **手かざしで走り出す理由**: ボタンを押すと機体が動いて，置いた位置がずれます．FL のセンサーに手をかざして離すなら，機体に触れずに始められます．
- どの待ちも，待っている間にフェイルセーフが発動したら `FailSafe_Halt()` に入ります．

### 6.5 `search_run.c`: 探索と最短走行

一番大きいファイルです(1,919 行)．探索・最短走行・帰り道・自立賞(AUTO)・ログ取りの連続走行を持ちます．
**判断(どこへ行くか)は logic 層の `SearchPlanner`，動き(どう走るか)はこのファイル**，という分け方です．
その間は，壁の観測 `WallObservation` と指令 `Action` だけでやり取りします．

#### 6.5.1 変数

| 変数 | 中身 |
|---|---|
| `s_map`(`WallMap`) | 機体の地図．探索で書き，最短走行の前に flash から読む |
| `s_planner`(`SearchPlanner`) | 探索の判断．最短走行では，作業領域(`work.solver`)を経路の計算に借りる |
| `s_events[512]`，`s_event_count` | 区画ごとの記録(位置・向き・壁・指令・計算の時間・センサーの値)．走り終わってから UART に出す |
| `s_log_file`，`s_log_failed` | ログのファイルを開けたか，途中で書けなくなったか |
| `s_gyro_offset` | 走る前に測り直したジャイロのゼロ点(ログに残す) |
| `s_run_kind`，`s_run_type` | 走り方の種類(ログの `RUN_TYPE`) |
| `s_search_v`，`s_search_turn_v`，`s_search_accel` | 探索の直進の速さ・スラロームの速さ・加速度(走る前に選ぶ) |
| `s_search_map`，`s_search_scope`，`s_search_algo` | 地図(初期化 / flash の地図に重ねる)・行き先(往復 / 片道 / 全面)・アルゴリズム |
| `s_search_slalom` | 探索で曲がるとき，スラロームか超信地旋回か |
| `s_slalom_pre_mm`，`s_slalom_post_mm`，`s_slalom_omega_dps`，`s_slalom_alpha_dps2`，`s_front_ref_sum` | 選んだスラロームの速さでの形と前壁補正の閾値(`ComputeSlalomOffsets`) |
| `s_known_prof`(`RunProfile`)，`s_known_list` | 探索の既知の区間をまとめて走るときの速さと指令の列 |
| `s_fast_v`，`s_fast_small_v`，`s_fast_accel`，`s_fast_decel` | 最短走行の直進の最高速度・小回りの速さ・加速度・減速度 |
| `s_route`(`CommandList`)，`s_run_small`，`s_run_large`(`RunList`) | 最短走行の区画の経路と，小回りだけ・大回りありの指令の列 |
| `s_fast_turn[RUN_TYPE_COUNT]`，`s_fast_front_ref_sum` | 最短走行の旋回の形と前壁補正の閾値(`ComputeFastTurns`) |
| `s_route_cost`，`s_route_est`，`s_route_count`，`s_route_est_by_type[3]` | 経路のコストと見積もりの時間(ログの `ROUTE`) |
| `s_spin_cells`，`s_spun[16][16]` | SEARCH_SPIN: 初めて入った区画で回るか，もう回った区画 |
| `s_long_*`，`s_band*` | LONG_LOG・FAST_BANDS で今何本目か(ログ用) |

#### 6.5.2 待ち方と位置の決め方

**待ちの関数**(どれもフェイルセーフを見て，ログを SD へ流す):

```c
static void CheckFailSafe(void) {
    if (FailSafe_IsTripped()) {
        // 原因をログに残し、ここまでのログを閉じてから止まる(FailSafe_Halt からは戻らない)
        Ev(LOG_EV_FAILSAFE, (float)FailSafe_GetCause(), FailSafe_GetFilteredVoltage(), 0.0f, 0.0f, 0.0f);
        App_ControlLoop_SetEnabled(false);
        if (s_log_file) {
            HAL_Delay(SEARCH_LOG_DECIMATION * 2u); // イベントが記録の行に入るのを待つ
            Logger_StreamEnd(NULL);
            s_log_file = false;
        }
        FailSafe_Halt();
    }
}

// 目標の距離が target_mm に届くまで待つ(区画の境界で壁を読むため、遅れないよう HAL_Delay しない)。
static bool WaitTargetDistance(float target_mm) {
    uint32_t t0 = HAL_GetTick();
    while (App_GetTargetDistance() < target_mm) {
        CheckFailSafe();
        PollLog();
        if (HAL_GetTick() - t0 > SEARCH_STEP_TIMEOUT_MS) return false;
    }
    return true;
}
```

**位置は「目標の距離の絶対値」で持つ**: 機体の基準点(今いる真ん中，または次に壁を読む境界)を，目標の距離 `s_pos_ref_mm` の値 `ref_mm` で覚えます．

```c
typedef struct {
    float ref_mm;      // 基準点の目標の距離(真ん中か、次の境界)
    bool at_center;    // 区画の真ん中で止まっている
} DrivePos;

// 今の速さのまま(または止まった状態から)、目標の距離が target_mm になる所まで直進する。
static void StartStraightToV(float target_mm, float v_max, float v_end, float accel) {
    float d = target_mm - App_GetTargetDistance();
    if (d < 1.0f) d = 1.0f;
    App_StartStraight(d, v_max, v_end, accel);
}
```

「次の境界まで 180mm 走る」ではなく「目標の距離が `ref_mm + 180` になる所まで走る」と指令します．
壁を読む・経路を計算する間に進んだ分は，`d = target − 今` で自然に引かれるので，ずれが積み重なりません．
尻当てで制御を有効にし直すと目標の距離は 0 に戻るので，`ref_mm` もそれに合わせます．

#### 6.5.3 動きの部品

| 関数 | 中身 | BlueEyes で言うと |
|---|---|---|
| `GoToNextBoundary(dp, cells, &obs, &sv)` | 次の境界へ向かい，境界の 12mm 手前で壁を読む．真ん中からなら半区画加速，境界からなら cells 区画．境界はいつもスラロームの速さで通る．境界から走るときは壁の制御と壁切れ補正を使う | `half_sectionA`，`one_sectionU` |
| `StopAtCenter(dp)` | 境界から半区画減速して真ん中で止まる(壁の制御は使わない) | `half_sectionD` |
| `Pivot(angle)` | 100ms 待つ → 超信地旋回(180°/s，1,800°/s²) → 100ms 待つ | — |
| `SetPosition(dp)` | 尻当て．後ろへ 100mm/s で 1,200ms 下がり(壁に当たった後も押す)，制御を切って 100ms 待ち，有効にし直して(そこが新しい基準)，40mm 前へ出て真ん中で止まる | `set_position` |
| `TurnBack(dp, pos, heading)` | 180°．前と右に壁 → 左 90° + 尻当てを2回．前と左に壁 → 右 90° + 尻当てを2回．それ以外はその場で 180° | `turn_back` |
| `TurnBackAtGoal(...)` | ゴール・スタートの 180°．壁が1つでもあれば尻当てで向きと位置をそろえる | `last_run` |
| `StartSequence(dp)` | スタート: 右 90° → 尻当て → 左 90° → 尻当て．区画の真ん中・北向きにそろえる | `start_sequence` |
| `SlalomTurn(dp, right, &obs, &sv)` | 小回り: 前壁補正をしながら曲がり始めを待つ → スラローム → 後ろのオフセット → 次の境界の 12mm 手前で壁を読む | — |
| `ReadWalls(&sv)` | `ad_*` を `WallSensorValues` に詰めて `WallSense_Judge`．見えた壁を直結の LED に出す | `get_wall` |

```c
static bool GoToNextBoundary(DrivePos *dp, uint8_t cells, WallObservation *obs, WallSensorValues *sv) {
    // 壁の制御は境界から境界までの1区画だけ(真ん中からの半区画加速では使わない)
    App_SetWallControl(!dp->at_center);
    bool from_boundary = !dp->at_center;
    float boundary0 = dp->ref_mm; // 境界から走るなら、今いる境界
    dp->ref_mm += dp->at_center ? HALF_SECTION_MM + SECTION_MM * (float)(cells - 1)
                                : SECTION_MM * (float)cells;
    // 壁を読む所(境界の SEARCH_WALL_READ_BEFORE_MM 手前)までに小回りの速さにしておく。
    StartStraightTo(dp->ref_mm - SEARCH_WALL_READ_BEFORE_MM, s_search_turn_v);
    if (from_boundary) {
        // 境界から境界へ走る間は、壁切れで次の境界の位置を直す
        EdgeCorr ec;
        EdgeCorr_Begin(&ec, boundary0);
        if (!WaitTargetDistanceEdge(&dp->ref_mm, &ec, SEARCH_WALL_READ_BEFORE_MM, s_search_turn_v)) return false;
    } else {
        if (!WaitTargetDistance(dp->ref_mm - SEARCH_WALL_READ_BEFORE_MM)) return false;
    }
    *obs = ReadWalls(sv);
    dp->at_center = false;
    return true;
}
```

- **境界はいつもスラロームの速さで通る**: 壁を読んで「曲がる」と決まると，すぐ(前壁補正なら範囲の手前の端から)曲がり始めることがあります．その時点からでは減速が間に合わないので，読む所までに小回りの速さにしておきます．区画の中では直進の速さまで加速します．
- 壁を読む所(境界の 12mm 手前)で，センサーは入ろうとする区画の壁を見ています．

```c
static bool SlalomTurn(DrivePos *dp, bool right, WallObservation *obs, WallSensorValues *sv) {
    App_SetWallControl(false); // 曲がる区画では壁の制御を使わない
    Ev(LOG_EV_TURN_KIND, 0.0f, right ? 1.0f : 0.0f, s_slalom_pre_mm, s_slalom_post_mm, 0.0f);
    float start = dp->ref_mm + s_slalom_pre_mm;
    if (!WaitSlalomStart(start, obs->front)) return false; // obs はこの(曲がる)区画の壁
    App_StartSlalom(right ? -90.0f : 90.0f, s_slalom_omega_dps, s_slalom_alpha_dps2);
    if (!WaitMotionDone()) return false;
    // 曲がっている間の道のりも目標の距離に足されているので、曲がり終わった所から後ろのオフセットぶん進む
    dp->ref_mm = App_GetTargetDistance() + s_slalom_post_mm;
    StartTurnStraightTo(dp->ref_mm);
    if (!WaitTargetDistance(dp->ref_mm - SEARCH_WALL_READ_BEFORE_MM)) return false;
    *obs = ReadWalls(sv);
    dp->at_center = false;
    return true;
}
```

前壁補正(`WaitSlalomStartV`)と壁切れ補正(`EdgeCorr_Check`)は 7.7 に書きます．

#### 6.5.4 探索のくり返し(`SearchLoop`)

```c
static bool SearchLoop(const DrivePos *dp_start, WallObservation obs, WallSensorValues sv) {
    DrivePos dp = *dp_start;
    while (1) {
        MazePos pos = s_planner.pos;
        Direction heading = s_planner.heading;
        uint32_t t0 = HAL_GetTick();
        SearchPhase phase_before = s_planner.phase;
        Action act = SearchPlanner_Step(&s_planner, obs);           // 今の区画の壁を渡して、次の指令をもらう
        Record(pos, heading, obs, sv, act, HAL_GetTick() - t0);     // STEP / STEP_INFO イベント
        if (s_planner.phase != phase_before) Ev(LOG_EV_PHASE, ...);
        ...(SEARCH_SPIN なら、初めての区画の真ん中で回る)
        bool ok = true;
        switch ((ActionType)act.type) {
            case ACTION_FORWARD: {
                bool used = false;
                ok = TryKnownRun(&dp, pos, heading, &obs, &sv, &used);   // 先の壁が分かっていればまとめて走る
                if (ok && !used) ok = GoToNextBoundary(&dp, act.cells, &obs, &sv);
                break;
            }
            case ACTION_TURN_RIGHT:
            case ACTION_TURN_LEFT:
                if (s_search_slalom && !dp.at_center) {
                    ok = SlalomTurn(&dp, act.type == ACTION_TURN_RIGHT, &obs, &sv);   // 止まらずに曲がる
                } else {
                    ok = StopAtCenter(&dp) && Pivot(...) && GoToNextBoundary(&dp, 1, &obs, &sv);
                }
                break;
            case ACTION_TURN_BACK:
                ok = StopAtCenter(&dp) && TurnBack(&dp, pos, heading) && GoToNextBoundary(&dp, 1, &obs, &sv);
                break;
            case ACTION_STOP:
            default:
                // ゴール・スタートに着いた(または行けない): 真ん中で止まって 180°
                ok = StopAtCenter(&dp);
                ...(FAILED なら終わり．片道ならゴールで終わり)
                ok = TurnBackAtGoal(&dp, s_planner.pos, s_planner.heading);
                ...(LED を全部点けて 1 秒待つ．DONE なら終わり)
                // ゴールに着いた: 向きを変えたことをプランナーに伝え、帰りを始める
                s_planner.heading = Dir_Opposite(s_planner.heading);
                obs = WallsFromMap(s_planner.pos, s_planner.heading);
                sv = (WallSensorValues){ 0, 0, 0, 0 };
                break;
        }
        if (!ok) { ...(TIMEOUT のイベント，止めて false) }
    }
}
```

- スタート区画の壁は，センサーで読まず「左右に壁があり前は開いている」と決まりで入れます．yuho の斜め前のセンサーは，真ん中では隣の区画の入口を見ているためです(`RunSearch`)．
- ゴールで 180° 回った後は，プランナーの向きを逆にして，今いる区画の壁を地図から作って渡します(`WallsFromMap`)．センサーで見ていない向きの壁を壊さないためです．
- 打ち切り(5 秒たっても動きが終わらない)は TIMEOUT のイベントを残して止まります．

#### 6.5.5 探索の始めと終わり

```
SearchMenu_Run(RUN → SEARCH)
  ├─ 地図・行き先・アルゴリズム・SPEED・ACCEL・SLALOM・TURN を選ぶ(ModeUI_SelectValue)
  ├─ ComputeSlalomOffsets()          選んだ速さでのスラロームの形，前壁補正の閾値，既知の区間の速さ
  └─ くり返し:
       ├─ 手かざしを待つ(ModeUI_WaitHandStartOrClick)
       ├─ PrepareStart("search")    1 秒待つ(うち 0.5 秒でジャイロの測り直し)，向きを 0 に，ログのファイルを開く(32MB 確保)
       ├─ RunSearch()
       │    ├─ 地図を初期化(か flash から読む)，SearchPlanner_Init，(全面なら StartFull)
       │    ├─ StartRun()           StartRunBegin(記録を始める，イベント，制御を有効に) + StartSequence(尻当て2回)
       │    └─ SearchLoop()
       └─ FinishSearchRun()         ゴールまで行けていれば地図を flash へ．地図をログに(LogMap)．ログを閉じる．結果を UART へ
```

`StartRunBegin` は記録を始めた直後に，モード・走り方・手かざし・ジャイロのゼロ点・リセットの原因(`BOOT`)・選んだ速さ(`SEARCH_PARAMS`，`SEARCH_MODE`，`FAST_PARAMS`)をイベントに残します．
ログだけで「何をどの設定で走らせたか」が分かるようにするためです．

`LogMap` は，地図(256 バイト)を 8 区画ずつ `MAP_CELLS` イベントに入れます(1つの値に2区画 = 16bit．CSV の有効数字 6 桁に収めるため)．32 個で約 0.2 秒かかります．

#### 6.5.6 最短走行

```
FastRun_Run(RUN → FAST)
  ├─ SPEED → ACCEL(SPEED に合う値から) → SMALL TURN → TURN(1 SMALL，2 LARGE，3 PIVOT)を選ぶ
  ├─ PrepareFastRoute()
  │    ├─ Flash_ReadUserData(&s_map)        地図がなければ全部の LED の点滅で止まる
  │    ├─ Dijkstra_Compute(KNOWN の見方)     分かっている壁だけ(未知 = 壁あり)
  │    ├─ Dijkstra_BuildRoute → s_route      区画の経路
  │    ├─ ComputeFastTurns()                 RunProfile_ForSpeeds: 旋回の形
  │    └─ RunPath_FromRoute → s_run_small(大回りなし)，s_run_large(大回りあり)
  └─ くり返し: 手かざし → PrepareStart("fast") → RunFast(PIVOT)か RunFastSlalom(SMALL / LARGE) → LogMap → ログを閉じる
```

- **経路はコストで選びます**(時間ではない)．時間で選ぶ `TimeDijkstra` は maze_sim で比べるためのものです．
- **PIVOT**(`RunFast`): 続く直進を1つにまとめて走り，曲がる所では真ん中で止まって超信地旋回します．
- **SMALL / LARGE**(`RunFastSlalom` → `RunList_Drive`): 指令の列をたどります．

```c
static bool RunList_Drive(const RunList *list, RunTrack start_track, float *ref_mm, float v_final, float end_before) {
    RunTrack tr = start_track;
    tr.at_center = true; // スタートは区画の中心
    for (uint16_t i = 0; i < list->count; i++) {
        RunType type = (RunType)list->items[i].type;
        Ev(LOG_EV_RUN_CMD, (float)i, (float)type, (float)list->items[i].halves, 0.0f, 0.0f);
        if (type == RUN_STOP) break;

        if (type == RUN_STRAIGHT) {
            float start = *ref_mm;
            float end = start + HALF_SECTION_MM * (float)list->items[i].halves;
            ...(次が旋回ならその速さで、最後なら v_final(0 なら止まる)で end に着く。FastStraightTo)
            continue;
        }

        // 旋回: 前のオフセット → 曲がる → 後ろのオフセット(どれも旋回の速さで)
        const FastTurn *t = &s_fast_turn[type];
        int q = RunType_QuarterTurns(type); // 時計回りが正
        ...(TURN_KIND のイベント)
        App_SetWallControl(false);
        bool front = FAST_FRONT_ENABLE && !RunType_IsLarge(type) && RunTrack_FrontWall(&tr);
        float start = *ref_mm + t->pre_mm;
        if (!WaitSlalomStartV(start, front, t->v_mm_s, s_fast_accel, s_fast_front_ref_sum)) return false;
        App_StartSlalom(-90.0f * (float)q, t->omega_dps, t->alpha_dps2);
        if (!WaitMotionDone()) return false;
        *ref_mm = App_GetTargetDistance() + t->post_mm;
        RunTrack_Turn(&tr, type);
        ...(後ろのオフセットを旋回の速さで進む)
    }
    return true;
}
```

- 直進(`FastStraightTo`)は，最高速度 `s_fast_v` まで加速し，次の旋回の速さまで減速して旋回に入ります．減速度は加速度と `FAST_DECEL_MAX_MM_S2`(5,000)の小さい方です．
  壁の制御は境界から境界の間だけ使い(中心から境界・境界から中心の半区画では使わない)，途中の壁切れで終わりの位置を直します．
- `RunTrack` は指令の列をたどりながら「今どの区画にいて，どちらを向いているか」を数え，小回りの前に「曲がる区画の奥に壁があるか」を地図から引きます(前壁補正に使う)．
  ただし最短走行の前壁補正は 2026-10-11 に切っています(`FAST_FRONT_ENABLE` = 0．10-10 の 16:10 ごろから FR が約 2 倍に読めて閾値が合わなくなったため)．
- 選んだ速さ → 加速度・減速度の表(`FAST_ACCEL_FOR_SPEED_MM_S2` など)は `SetFastAccelForSpeed` が引きます．

#### 6.5.7 帰り道・連続走行・自立賞

| 関数 | モード | 中身 |
|---|---|---|
| `ReturnToStart(pos, heading, goals, n, full)` | (部品) | 最短走行でゴールに着いた後，探索の帰りと同じ方法でスタートへ戻る．走りながら見た壁も地図に書き足す(flash には残さない)．full なら，ゴールから全面探索をしてスタートへ |
| `FastRunAndReturn(type, ..., full_back, &why)` | (部品) | 最短走行を1本走り(ログ `fast`)，ゴールからスタートへ戻る(ログ `back`，full なら `search`) |
| `LongLogRun_Run` | LONG_LOG | 探索を「直進の速さ × スラロームの速さ」の組み合わせで，次に最短走行を小回り・大回りで，2 回ずつ続けて走る．段と番号を選んで途中から始められる |
| `FastSweep_Run` | FAST_SWEEP | 直進の速さ・小回りの速さの範囲と走り方を選び，全部の組み合わせを1回の手かざしで走る |
| `FastBands_Run` | FAST_BANDS | `params.h` の `FAST_BANDS`(速さ・加速度・減速度・小回り・走り方の組)を，選んだ範囲で遅い順に走る |
| `AutonomousRun_Run` | AUTO(自立賞) | 1回の手かざしで，探索(往復．600 / 500) → 最短走行(1,200，小回り 600) + 帰り道 × 4 本．最後の1本の後は帰り道の代わりに全面探索をして地図を flash に残す．設定は全部 `params.h` の `AUTONOMOUS_*`(選ぶものはない) |

- **1回の手かざしで続けて走る**: 試験の当日に取れるログを増やすため，置き直さずに続けます(ユーザーの方針)．止まったら，何本目かを LED の棒グラフで点滅させます．
- 走る前に，止まった状態の電池の電圧(ならした値)が 7.5V(`LONG_LOG_MIN_VBAT_V`)より低ければ止まります(AUTO は止まらない)．
- 1本ごとに別のログのファイルになります(例: AUTO は `search` → `fast` → `back` → … → `fast` → `search` の 9 ファイル)．

#### 6.5.8 既知の区間をまとめて走る(`TryKnownRun`)

探索で「まっすぐ進む」と決まったとき，その先の区画の壁が全部分かっていれば，そこで壁を読む必要はありません．
そこで，最短走行と同じ指令の列にしてまとめて走ります(直線は探索の直進の速さまで加速．`SEARCH_KNOWN_LARGE` = 0 なので大回りは使わない)．

```c
static bool TryKnownRun(DrivePos *dp, MazePos c0, Direction h0, WallObservation *obs, WallSensorValues *sv, bool *used) {
    *used = false;
    if (!SEARCH_KNOWN_FAST_ENABLE || dp->at_center || s_spin_cells) return true;
    static Direction moves[MAZE_CELL_COUNT];
    uint16_t m = SearchPlanner_KnownRun(&s_planner, SEARCH_KNOWN_MIN_MOVES, moves);   // logic の先読み
    if (m == 0u) return true;
    bool use_large = SEARCH_KNOWN_LARGE && ...;
    if (!RunPath_FromKnownRun(moves, m, &s_known_prof, use_large, &s_known_list)) return true;
    ...(終わりの区画 E を求める)
    *used = true;
    Ev(LOG_EV_KNOWN_RUN, (float)(m + 1u), (float)s_known_list.count, use_large ? 1.0f : 0.0f, (float)e.x, (float)e.y);
    float ref = dp->ref_mm - HALF_SECTION_MM; // 1つ手前の区画 P の真ん中
    ...
    if (!RunList_Drive(&s_known_list, start_track, &ref, s_search_turn_v, SEARCH_WALL_READ_BEFORE_MM)) return false;
    dp->ref_mm = ref; // E の入口の境界
    dp->at_center = false;
    s_planner.pos = e;                // プランナーの位置を、まとめて走った先へ進める
    s_planner.heading = moves[m];
    *obs = ReadWalls(sv);
    return true;
}
```

- 終わりは，まだ分かっていない区画か目的地(ゴール・スタート)の入口の境界です．そこで壁を読み，探索に戻ります．
- まとめて走った区画の分は `SearchPlanner_Step` を呼ばないので，プランナーの位置と向きをここで進めます．
- 先読み(`SearchPlanner_KnownRun`)と指令の列(`RunPath_FromKnownRun`)は logic 層にあり，maze_sim の探索の時間の見積もりでも同じものを使います．

### 6.6 試験のモード

| モード | ファイル | 中身 | ログ |
|---|---|---|---|
| SENSOR | `test_mode.c` | ジャイロ・電池・エンコーダ・壁センサー・自己位置を 100ms ごとに UART へ出し続ける(フェイルセーフが発動しても止めない) | なし |
| SENSOR_LOG | `sensor_log.c` | ボタン → 0.5 秒後から 3 秒，止まったまま壁センサーを記録し，平均・最小・最大と壁の判定を出す | RAM → `sensor/wall_NNNN` |
| VEL_PID | `vel_pid_test.c` | 手かざし → 目標を 0 → 200mm/s(1 秒) → 0 のステップ | RAM → `vel_pid/step_NNNN` |
| STRAIGHT | `straight_test.c` | 選んだ速さ・加速度で 6 区画(1,080mm)走って止まる | RAM → `straight/wall_run_NNNN` |
| STRAIGHT_SWEEP | `straight_test.c` | 速さと加速度の範囲を，通路を行き来しながら続けて走る(端で 180° と尻当て) | RAM → `straight/sweep_NNNN` |
| PIVOT | `pivot_test.c` | 手かざし → 左 90° → 0.5 秒 → 右 90°(角速度を選ぶ) | RAM → `pivot/turn90_NNNN` |
| SLALOM | `slalom_test.c` | 尻当てで真ん中にそろえてから，小回り・大回り 90°・大回り 180° のどれかを1回(クリックで種類と向きを選ぶ．壁の制御なし) | RAM → `slalom/<種類>_NNNN` |
| SLALOM_SWEEP | `slalom_test.c` | 小回りを速さを上げながら，右で行って左で戻る | RAM → `slalom/s90r_NNNN` など |
| SENSOR_SPIN | `sensor_spin.c` | 区画の真ん中で左に 360°，右に 360° ゆっくり回りながら壁センサーを記録(plant_sim の壁センサーのモデル用) | SD へ流す → `sensor/spin_NNNN` |
| SEARCH_SPIN | `search_run.c` | 探索で，初めて入った区画ごとに真ん中で同じように回る | SD へ流す → `search/spin_NNNN` |
| PARTY | `party_mode.c` | 宴会芸．床ごと回されても同じ向き・位置を保つ(止まっている間も制御を効かせているので戻る) | SD へ流す → `party/hold_NNNN` |
| STREAM_TEST | `stream_test.c` | モーターを動かさずに，走りながら流すログを試す(間隔 1 / 5ms を選ぶ) | SD へ流す → `stream/test_NNNN` |
| LED_TEST，LED_ALL_ON | `led_test.c` | シフトレジスタの LED を1つずつ点ける / 全部点けたまま | なし |
| SD_DUMP，SD_DUMP_ALL | `sd_dump.c` | SD のログを UART で PC へ送る(送ったものは `sent/` へ移す / 全部送る) | — |

試験のモードの形はほぼ同じです．

```c
void StraightTest_Run(void) {
    s_v_max = ModeUI_SelectValue("SPEED", "mm/s", kSpeeds, ..., STRAIGHT_TEST_V_MAX);   // 値を選ぶ
    s_accel = ModeUI_SelectValue("ACCEL", "mm/s2", kAccels, ..., STRAIGHT_TEST_ACCEL);
    ...(設定を UART に出す．書き込んだプログラムの値をログと突き合わせるため)
    if (FailSafe_IsTripped()) FailSafe_Halt(); // 起動時の低電圧など
    SetupLogger();                            // 列を登録する
    while (1) {
        ModeUI_WaitHandStart();               // 手かざし
        HAL_Delay(STRAIGHT_TEST_START_DELAY_MS - GYRO_RECAL_MS); // 手を離す時間
        printf("gyro z offset: %.1f\r\n", App_RecalibrateGyroZ(GYRO_RECAL_MS));
        RunOnce();                            // 制御を有効に → 記録 → 走る → 記録を止める → 無効に
        SdSaveResult saved = ModeUI_SaveLogToSD(); // SDがあれば自動で保存(UARTの線なしでも残る)
        ...(ボタンで UART へ送る)
    }
}
```

**SD_DUMP の送り方**(`sd_dump.c`): `FILE_START\r\n<path>\r\nSIZE:<bytes>\r\n<中身>FILE_END\r\n` の枠で1ファイルずつ送ります．途中で読めなくなっても，PC の受信がずれないよう `SIZE` の分は必ず送り切り(残りは 0)，最後を `FILE_ERROR` にします．

### 6.7 app 層と他の層のつながり

```
 main.c ──► ModeUI_Select ──► ModeUI_Run ─┬─► SearchMenu_Run / FastRun_Run / AutonomousRun_Run ... (search_run.c)
                                          ├─► StraightTest_Run / PivotTest_Run / SlalomTest_Run ... (試験)
                                          └─► SdDump_Run ...

 search_run.c ──► logic/maze (SearchPlanner_*，Dijkstra_*，RunPath_*，MazePrint_Map)
              ──► logic/control/slalom.c (Slalom_*)，logic/wall_sense.c
              ──► app/control_loop.c (App_Start*，App_Wait 用の Get*，App_Set*)
              ──► app/logger.c (Logger_Stream*，Logger_Event)，app/run_log.c
              ──► interface (Flash_*，LED_*，ad_* を読む)

 control_loop.c(割り込み) ──► interface (Encoder，ICM_ReadGyro，Motor，Battery)
                         ──► logic (Odometry，Kinematics，VelocityPID，VelocityProfile，WallControl)
                         ──► app (FailSafe_Update，Logger_Event)
```

### 6.8 中身のないヘッダ

| ヘッダ | 中身 | 使っている所 |
|---|---|---|
| `app/robot_state.h` | 空(0 行) | `mode_ui.h`，`drive_sequence.h`，`search_sequence.h` が include する |
| `app/drive_sequence.h` | interface・logic のヘッダを include するだけ | どこからも include されていない |
| `app/search_sequence.h` | 同上 | どこからも include されていない |
| `logic/control/position_pid.h`，`logic/state_estimation/gyro_fusion.h` | 空(include ガードだけ) | `drive_sequence.h` |
| `interface/timer.h` | コメントだけ | — |

層の構成を決めた最初(2026-10-02)に作った「置き場所」の名残です．実際の処理は `control_loop.c`，`search_run.c` などに入りました．

---

## 7. 制御の解説

この章では，機体をどう動かしているか(制御の方法)を，式と理由と数字で説明します．
コードの場所は主に `app/control_loop.c` の `App_ControlTick`(6.1.4)です．
プラントモデル(機体がどう動くかのモデル)の詳しい話は [plant_model.md](plant_model.md) にあります．

### 7.1 全体の形: カスケード制御 + 2自由度

```
 メイン:  App_StartStraight / Pivot / Slalom(距離・速さ・加速度)
              │ s_pending → s_start_pending(次の tick で取り込む)
              ▼
 ┌───────────────────────── 割り込み(1ms)───────────────────────────────────────┐
 │                                                                                │
 │  台形(VelocityProfile)── v_ref, a_ref(並進)/ ω_ref, α_ref(回転)            │
 │      │                                                                         │
 │      ├─ 積分 ─► s_ref(目標の距離)        θ_axis(迷路の軸の向き)              │
 │      │                                      + 壁の制御のオフセット ─► θ_ref     │
 │      │                                                                         │
 │      │   位置のループ   Δv = K_pos (s_ref − s)                  s: 車輪の平均の積分 │
 │      │   角度のループ   Δω = K_θ (θ_ref − θ) + K_ω (ω_ref − ω)  θ, ω: ジャイロ   │
 │      │         │                                                               │
 │      │         ▼                                                               │
 │      │   運動学: (v_ref + Δv, ω_ref + Δω) ─► 車輪の目標 v_L*, v_R*                │
 │      │                                          │                              │
 │      │                                          ▼                              │
 │      └─ FF: (v_ref, ω_ref, a_ref, α_ref だけ) ─► 電圧 = FF + PI(v_i* − v_i)        │
 │                                                     │                          │
 │                                                     ▼                          │
 │                                     duty = 電圧 / 電池電圧 ─► PWM(±4199)        │
 └────────────────────────────────────────────────────────────────────────────────┘
```

- **カスケード(入れ子)**: 外側に位置(並進の距離)と向き(角度・角速度)のループ，内側に車輪ごとの速さのループがあります．外側のループの出力は「車輪の速さの目標への上乗せ」です．
- **2自由度**: 電圧のほとんどは**目標だけから計算する FF**(フィードフォワード)が出し，**FB(PI と外側のループ)は見込みとのずれだけ**を直します．FF には実測も外側の補正も入れません．
- **単位は物理量**: 中は mm，mm/s，rad/s，deg，V で計算し，最後に電池の電圧で割って PWM にします．

### 7.2 目標の作り方

**台形**(5.3): 直進は並進の速さ，超信地旋回とスラロームは角速度を，同じ台形のコードで作ります．台形は速さ(v，ω)と加速度(a，α)を毎 tick 出します．

**目標の距離と目標の向きは積分で作り，動きごとに戻さない**:

```c
    if (control_active) {
        s_angle_axis_deg += s_target_omega_dps * CONTROL_DT_S;   // 迷路の軸の向き
        s_pos_ref_mm += s_target_mm_s * CONTROL_DT_S;            // 目標の距離
        s_dist_mm += 0.5f * (s_actual.left_mm_s + s_actual.right_mm_s) * CONTROL_DT_S; // 進んだ距離
        if (!s_position_hold || s_wall_push) s_pos_ref_mm = s_dist_mm; // 位置を保たない間は、今の距離に合わせておく
        if (s_wall_push) {                                        // 壁に押し当てている間は、壁にそろう向きに任せる
            s_angle_axis_deg = s_gyro_angle_deg;
            s_wall_offset_deg = 0.0f;
        }
    } else {                                                      // 無効の間は今の向き・0 に合わせておく
        s_angle_axis_deg = s_gyro_angle_deg;
        s_wall_offset_deg = 0.0f;
        s_pos_ref_mm = 0.0f;
        s_dist_mm = 0.0f;
    }
```

- 制御を有効にした時点の向きと位置が基準(0)になります．その後は，止まっても旋回しても戻しません．
- たとえば超信地旋回で 90° 回ると，台形の角速度を積分した `s_angle_axis_deg` はちょうど 90° 進みます．実際の向きが 89.5° で止まっても，目標は 90° のままなので，次の動きの間に 0.5° が直されます．**1回ごとの小さなずれが積み重なりません**(`development_log.md` 3.6 (6))．
- 目標の距離は，メインが「次の境界はどこか」を決めるのにも使います(6.5.2)．

### 7.3 内側のループ: 車輪の速さ(FF + PI)

#### 7.3.1 式

左右の車輪 i(L，R)ごとに，

```
FF 用の目標:  (v_L^ff, v_R^ff) = RobotToWheel(v_ref, ω_ref)
              (a_L^ff, a_R^ff) = RobotToWheel(a_ref, 1.5 × α_ref)          … 1.5 = ANGULAR_FF_ACC_SCALE
FF_i   = FRIC_i × sign(v_i^ff) + GAIN_i × v_i^ff + ACC_i × a_i^ff
         (+ 超信地旋回のときだけ，横にこする摩擦 PIVOT_FF_FRIC)

FB 用の目標:  (v_L*, v_R*) = RobotToWheel(v_ref + Δv, ω_ref + Δω)          … Δv, Δω は外側のループ(7.4，7.5)
PI_i   = Kp × e_i + Ki × ∫e_i dt,   e_i = v_i* − v_i                     … 出力は ±8.4V(尻当て中は ±4V)

電圧_i = FF_i + PI_i
PWM_i  = 電圧_i / V_bat × 4199        … V_bat はならした電池の電圧(5V より小さければ 5V)．±4199 で頭打ち
```

```c
    float ff_l = VELOCITY_FF_FRIC_L * SignOf(target_wheel_ff.left_mm_s)
               + VELOCITY_FF_GAIN_L * target_wheel_ff.left_mm_s
               + VELOCITY_FF_ACC_L  * target_wheel_acc.left_mm_s;
    float ff_r = ...(右も同じ)

    // 超信地旋回(直進の目標が0で、旋回の目標がある)では、タイヤが横にこすれる摩擦を足す。
    if (s_target_mm_s == 0.0f && s_target_acc == 0.0f && s_target_omega_dps != 0.0f) {
        if (s_target_omega_dps > 0.0f) {   // 反時計回り(左回り): 右の車輪が前へ、左が後ろへ
            ff_l -= PIVOT_FF_FRIC_CCW_L;
            ff_r += PIVOT_FF_FRIC_CCW_R;
        } else {                           // 時計回り(右回り): 左の車輪が前へ、右が後ろへ
            ff_l += PIVOT_FF_FRIC_CW_L;
            ff_r -= PIVOT_FF_FRIC_CW_R;
        }
    }
    ...
    out = VelocityPID_Update(&s_vpid, target_wheel, s_actual, CONTROL_DT_S);
    ...
    s_pwm.left  = VoltageToPWM(ff_l + out.left_mm_s,  vbat);
    s_pwm.right = VoltageToPWM(ff_r + out.right_mm_s, vbat);
    Motor_Drive(s_pwm.left, s_pwm.right);
```

```c
// モーター電圧[V]を、そのときの電池電圧で割ってdutyにし、符号付きPWMレンジ[-PWM_MAX, PWM_MAX]へ変換・クランプする
static int16_t VoltageToPWM(float volt, float vbat) {
    float pwm = volt / vbat * (float)PWM_MAX;
    if (pwm > (float)PWM_MAX) return (int16_t)PWM_MAX;
    if (pwm < -(float)PWM_MAX) return (int16_t)-PWM_MAX;
    return (int16_t)pwm;
}

// 摩擦FF用の符号。目標0のときは0(止まっている所に摩擦ぶんの電圧をかけない)。
static float SignOf(float v) {
    if (v > 0.0f) return 1.0f;
    if (v < 0.0f) return -1.0f;
    return 0.0f;
}
```

#### 7.3.2 値

| 値 | 左 | 右 | 単位 | 決め方(`params.h` のコメントの要約) |
|---|---|---|---|---|
| `VELOCITY_FF_FRIC_*`(摩擦) | 0.32 | 0.16 | V | 2つの速さの定常の電圧から直線で近似し，巡航中の I 項で詰めた．右は車軸のねじを締め直して軽くなった |
| `VELOCITY_FF_GAIN_*`(速さに比例) | 0.00075 | 0.00050 | V/(mm/s) | 同上 |
| `VELOCITY_FF_ACC_*`(加速に比例) | 0.000275 | 0.000275 | V/(mm/s²) | 加速・減速の電圧の平均．加速度を変えたログで I 項が比例して正だったので 10% 上げた |
| `ANGULAR_FF_ACC_SCALE` | 1.5 | | — | 回転の加速度の FF だけ 1.5 倍．スラロームで回る速さが目標より遅れていたため(2026-10-10) |
| `PIVOT_FF_FRIC_CCW_*` | 0.57 | 0.69 | V | 超信地旋回(左回り)の横にこする摩擦．2本のログの I 項から直線で補間して I 項が 0 になる値 |
| `PIVOT_FF_FRIC_CW_*` | 0.64 | 0.76 | V | 同(右回り) |
| `VELOCITY_KP` | 0.015 | | V/(mm/s) | ステップで立ち上がりに I 項が溜まって 20% 行き過ぎたので 0.0094 から上げた(12% に減った) |
| `VELOCITY_KI` | 0.0376 | | V/(mm/s)/s | PWM の単位で調整した値を電圧に換算 |
| `VELOCITY_KD` | 0 | | | 使っていない |

どのログのどの区間から何を読んでこれらの値にしたかは，シミュレータの記事の 5.3〜5.6 に書きました．

例(計算): 500mm/s で巡航するときの FF は 左 0.32 + 0.00075 × 500 = 0.695V，右 0.16 + 0.0005 × 500 = 0.41V．
2,000mm/s² で加速する間は，さらに 0.000275 × 2,000 = 0.55V を足します．電池が 8.0V なら，左の 0.695V は duty 8.7%(PWM 約 365)です．

#### 7.3.3 なぜこの形か

**電圧で考える理由**: DC モーターの式はおおよそ「電圧 = 摩擦の分 + 速さに比例する分(逆起電力など) + 加速に比例する分」です．
PWM の duty で考えると，電池が 8.2V から 7.4V に下がるだけで，同じ duty でも出る電圧が 10% 変わり，ゲインの効き方がずれます．
電圧で考えて最後に電池の電圧で割れば，電池の減り方によらず同じ効き方になります．FF の各項にも意味が付きます(「摩擦で 0.32V」)．

**FF を目標だけから作る理由**: FF に実測や外側の補正を混ぜると，止まっているとき(目標 0，補正がほぼ 0)に補正の小さな揺れで `sign()` の符号が入れ替わり，摩擦の電圧(±0.3V)がバタバタと反転します．
目標だけから作れば，目標が 0 の間は摩擦の電圧も 0 です(`SignOf(0) = 0`)．

**FF が主役の理由**: FB だけだと，ずれが出てから直すので必ず遅れます．FF なら最初から目標どおりの電圧を出せます．
さらに，FF が合っていれば定常の I 項は 0 になるので，**ログの I 項(`i_l`，`i_r`)が FF の正しさを測る目盛り**になります．
I 項が正なら FF が足りない，負なら多すぎる，と読めます(調整の手順は `development_log.md` 6.1)．

**超信地旋回だけ別の摩擦**: その場で回るときはタイヤが横にこすれます(前後に2輪ずつあるため)．直進用の式では 0.75〜0.84V 足りませんでした．回る向きでも要る電圧が違うので4つに分けています．
「並進の目標が 0 で回転の目標がある」ときだけ足すので，スラロームでは足しません．

**回転の加速度の FF を 1.5 倍にする理由**: 機体の回転は，並進に比べて回しにくい(回転の慣性)ためです．
スラロームで回る速さを変えるたびに機体が遅れてついていっていたので，回転の加速度の分だけ FF を増やしました．
plant_sim で実機の回り方に合わせた値(回転の重さ ÷ 並進の重さ = 1.587)とも近い値です(ログの読み方と確かめはシミュレータの記事の 5.6)．

#### 7.3.4 速さの目安(計算)

FF の式は，車輪ごとの次のモデルの逆です(摩擦を除く)．

```
ACC × dv/dt + GAIN × v = u      →   1次遅れ  K / (T s + 1)，  K = 1/GAIN，T = ACC/GAIN
```

T は 左 0.367s，右 0.550s(計算)．これに P のゲイン Kp をかけると，一巡のゲインが 1 になる角周波数は ω_c ≈ Kp/ACC = 0.015 / 0.000275 ≈ **55rad/s(時定数 約 18ms)**です(計算)．
ACC は左右で同じなので，K と T が左右で違っても ω_c は同じになります([plant_model.md](plant_model.md) 2.6)．
I の効く速さ(PI の零点)は Ki/Kp ≈ 2.5rad/s で，摩擦の見込み違いのような定常のずれを，約 0.4 秒かけて消す役です(計算)．

制御の周期 1ms は，この時定数(18ms)より十分短く，1 周期の遅れ(約 1ms)の影響は小さいと見ています．

### 7.4 外側のループ: 向き(角度・角速度)

```
Δω = K_θ × (θ_ref − θ) + K_ω × (ω_ref − ω)          ±6 rad/s(約 344°/s)で頭打ち
θ_ref = θ_axis + 壁の制御のオフセット                 θ_axis = ∫ω_ref dt(有効にした時点が基準)
θ = ∫ω_gyro dt(起動から．走る前に 0 にする)           ω = ジャイロの Z
```

```c
    float omega_ref = s_target_omega_dps * DEG_TO_RAD;
    float omega_meas = s_gyro_z_dps * DEG_TO_RAD;
    float angle_err_deg = s_angle_ref_deg - s_gyro_angle_deg;
    float ang_corr = 0.0f;
    // 制御が有効な間は、止まっていても常に効かせる(止まっている間も向きを保つ)
    if (ANGULAR_CONTROL_ENABLE && !s_wall_push && control_active) {
        ang_corr = ANGLE_KP * angle_err_deg * DEG_TO_RAD + ANGULAR_KP * (omega_ref - omega_meas);
        if (ang_corr > ANGULAR_CORR_LIMIT_RAD_S) ang_corr = ANGULAR_CORR_LIMIT_RAD_S;
        if (ang_corr < -ANGULAR_CORR_LIMIT_RAD_S) ang_corr = -ANGULAR_CORR_LIMIT_RAD_S;
    }
```

| 値 | `params.h` | 単位 |
|---|---|---|
| `ANGLE_KP`(K_θ) | 25 | 1/s(角度は rad で計算) |
| `ANGULAR_KP`(K_ω) | 0.5 | — |
| `ANGULAR_CORR_LIMIT_RAD_S` | 6.0 | rad/s |

**角度のずれが縮む速さ(計算)**: 内側(車輪の速さ)が十分速く，機体の角速度 ω が ω_ref + Δω になるとします．
角度の誤差を e = θ_ref − θ とすると de/dt = ω_ref − ω なので，

```
ω_ref − ω = −K_θ e − K_ω (ω_ref − ω)
→ (1 + K_ω)(ω_ref − ω) = −K_θ e
→ de/dt = −K_θ / (1 + K_ω) × e
```

誤差は時定数 (1 + K_ω)/K_θ = (1 + 0.5)/25 = **0.06 秒**で縮みます．内側の時定数(約 18ms)より 3 倍ほど遅いので，「内側は十分速い」という前提とおおよそ合います．

- `ANGLE_KP` は 15 → 25 にしました．15 では超信地旋回で FF の足りない分を受けるのに 2〜3° のずれが要っていました．25 にすると 1〜2° に減り，止まった後の揺れも出ませんでした(2026-10-07)．
- **止まっている間も効かせます**．止まったら制御を切る(閾値で I 項を捨てるなど)作り方もありますが，yuho では切りません．振動が出たらゲインで直します(ユーザーの方針)．PARTY モードで床ごと回しても同じ向きに戻るのは，これが常に効いているからです．
- `GYRO_Z_SIGN` が逆だと正帰還になって回り出します(`params.h` のコメント)．

### 7.5 外側のループ: 位置(並進)

```
Δv = K_pos × (s_ref − s)          ±200mm/s で頭打ち
s_ref = ∫v_ref dt，  s = ∫(v_L + v_R)/2 dt(どちらも有効にした時点が 0)
```

```c
    float pos_corr = 0.0f;
    // 角度と同じく、止まっていても常に効かせる(止まっている間も位置を保つ)
    if (POSITION_CONTROL_ENABLE && s_position_hold && !s_wall_push && control_active) {
        pos_corr = POSITION_KP * (s_pos_ref_mm - s_dist_mm);
        if (pos_corr > POSITION_CORR_LIMIT_MM_S) pos_corr = POSITION_CORR_LIMIT_MM_S;
        if (pos_corr < -POSITION_CORR_LIMIT_MM_S) pos_corr = -POSITION_CORR_LIMIT_MM_S;
    }
```

- `POSITION_KP` = 10/s．位置のずれは時定数 1/10 = **0.1 秒**で縮みます(計算)．
- 入れる前は，止まる直前に静止摩擦に負けて −4.5mm のずれが残っていました(I 項だけでもゆっくり縮むが，止まる直前は摩擦に負ける)．
- 超信地旋回の間は目標の距離が変わらないので，回りながら前後に動かないように保ちます．
- `App_SetPositionHold(false)` の間は，目標の距離を今の距離に合わせ続けます(true に戻しても補正が跳ばない)．

### 7.6 壁の制御: 向きをずらして真ん中へ戻る

```
誤差 = (L − REF_L) − (R − REF_R)          片側だけなら その側の差 × 2(符号は右が逆)．使える壁がなければ 0
オフセットの目標 [deg] = −WALL_KP_DEG × (500 / max(v, 100)) × 誤差      ±5° で頭打ち
オフセット: 目標へ 90°/s まで近づける
θ_ref = θ_axis + オフセット
```

```
 壁センサー L, R ─► WallControl_Update(logic)─► オフセットの目標 ─► 90°/s で近づける ─► θ_ref = θ_axis + オフセット
                     (切れ目は 40mm 使わない)                                                  │
                                                                                               ▼
                                                                                 角度のループ(7.4)─► Δω ─► 車輪
```

**いつ使うか**: 次の条件が全部そろったときだけです(6.1.4 の 5)．

- 制御が有効で，並進の目標が正，回転の目標が 0(まっすぐ進んでいる)
- `WALL_CONTROL_ENABLE` が 1 で，メインが `App_SetWallControl(true)` にしている

探索では，**区画の境界から境界までの直進だけ**で使います(BlueEyes と同じ)．真ん中からの半区画・真ん中までの半区画・曲がる区画・尻当てでは使いません．真ん中ではセンサーが柱のあたりを見るためです．
最短走行の直進でも，境界から境界の間だけ使います(6.5.6)．

**なぜオフセットの形か**: 最初は「誤差に比例して向きを回す速さ」(向きを積分する形)にしていました．すると大きく寄ったときに向きが 8.7° 回ったまま残り，曲がった後に斜めのまま壁にぶつかりました(2026-10-07)．
オフセットの形なら，真ん中に戻れば(誤差 0)オフセットも 0 になり，向きは迷路の軸に戻ります．迷路の軸(θ_axis)は壁の制御とは関係なく台形の積分で決まるので，壁の制御で向きの基準がずれることもありません．

**なぜゲインを 1/v にするか**: 横に戻る速さは v × sin(オフセット) です．ゲインを 1/v にすると，真ん中に戻るまでの時間が速さによらず同じになります．

**横に戻る速さ(計算．未確認)**: 横のずれを y(左が正)，横のセンサーの傾きを k [AD/mm] とすると，両側の壁があるとき誤差 ≈ 2ky です．
向きがオフセットにすぐついていくとすると，

```
dy/dt = v × オフセット[rad] = −v × (0.03 × 500/v) × 2k y × π/180 = −(0.524 × k) y
```

で，時定数は 1/(0.524k) 秒です．速さによらないことが式からも分かります．
k は探索のログからの見積もりで約 7.8AD/mm，plant_sim のセンサーのモデルでは約 4.5AD/mm なので(どちらが正しいかは分かっていない)，時定数は **0.25〜0.42 秒**です．
500mm/s なら，時定数の間に 120〜210mm(0.7〜1.2 区画)進みます．オフセットは ±5° で頭打ちになるので，大きくずれたとき(k = 7.8 で約 11mm 以上)は，一定の角度で戻ります．

**オフセットを変える速さに上限(90°/s)**: 壁が切れたときなどに目標の向きが跳ばないためです．

### 7.7 メインの側の位置の補正

7.3〜7.6 は割り込みの中で「目標に合わせる」制御です．それとは別に，メインが区画の境界の位置(目標の距離の基準 `ref_mm`)を，センサーで見つけた手がかりで直します．
エンコーダの距離はタイヤの滑りや直径のずれで少しずつずれるので，迷路の壁という「本当の位置の手がかり」で合わせ直すのが目的です．

#### 7.7.1 壁切れ補正(進む向きの位置)

横の壁がなくなった瞬間(L か R がしきい値を上から下へ切った瞬間)は，機体が区画の境界を決まった距離だけ過ぎた所にいるはずです．
左は `WALL_EDGE_POS_L_MM` = 78mm，右は `WALL_EDGE_POS_R_MM` = 83mm です(探索・最短走行のログ 200 回から．右が約 5mm 遅く切れる)．

```c
static bool EdgeCorr_Check(EdgeCorr *ec, float *corr) {
    uint8_t side;
    float pos;
    uint32_t seq = App_GetWallEdge(&side, &pos);          // 割り込みが見つけた壁切れ
    if (seq == ec->seq) return false;                     // 新しいものがない
    ec->seq = seq;
    float edge_mm = (side == 1u) ? WALL_EDGE_POS_R_MM : WALL_EDGE_POS_L_MM;
    // 一番近い境界(boundary0 + 1区画 × k)を選ぶ
    float k = floorf((pos - edge_mm - ec->boundary0) / SECTION_MM + 0.5f);
    if (k < 0.0f) k = 0.0f;
    float expected = ec->boundary0 + k * SECTION_MM + edge_mm;
    float c = pos - expected;
    if (c > WALL_EDGE_WINDOW_MM || c < -WALL_EDGE_WINDOW_MM) return false; // 予想から外れすぎ(使わない)
    if (c > WALL_EDGE_MAX_CORR_MM) c = WALL_EDGE_MAX_CORR_MM;
    if (c < -WALL_EDGE_MAX_CORR_MM) c = -WALL_EDGE_MAX_CORR_MM;
    Ev(LOG_EV_EDGE_CORR, (float)side, WALL_EDGE_CORR_ENABLE ? c : 0.0f, expected, pos, 0.0f);
    if (!WALL_EDGE_CORR_ENABLE) return false;
    ec->boundary0 += c;
    *corr = c;
    return true;
}
```

- c が正 = 思っていたより遅く壁が切れた = 機体は思っていたより後ろにいる → 次の境界(とその先の基準)を c だけ先へずらします．
- 呼ぶ側(`WaitTargetDistanceEdge`，`FastStraightTo`)は，ずらした所で台形を今の速さから引き直します．
- 柱の横で一瞬だけ跳ねた値に引っかからないよう，その前に 30mm 以上壁が続いたときだけ数えます(割り込みの側，6.1.6)．
- 予想から ±30mm より外れた壁切れは読み違いか別の壁とみなして使わず，1回に直すのは ±20mm までです．
- 結果はイベント `EDGE_CORR`(side，corr，expected，edge_pos)に残るので，`WALL_EDGE_POS_*` はログを見て合わせます．

#### 7.7.2 前壁補正(スラロームの曲がり始め)

小回りで曲がる区画の奥に壁があるとき，その壁までの距離で曲がり始めの位置を合わせます．

```c
static bool WaitSlalomStartV(float start, bool front_wall, float v, float accel, float ref_sum) {
    if (!SLALOM_FRONT_ENABLE || !front_wall) {
        StartStraightToV(start, v, v, accel);
        return WaitTargetDistance(start);                  // 距離で決めた所で曲がり始める
    }
    float lo = start - SLALOM_FRONT_WINDOW_MM;
    float hi = start + SLALOM_FRONT_WINDOW_MM;
    StartStraightToV(hi, v, v, accel); // 範囲の終わりまで同じ速さで進めておく
    if (!WaitTargetDistance(lo)) return false;
    bool by_sensor = false;
    uint32_t sum = 0;
    while (App_GetTargetDistance() < hi) {
        CheckFailSafe();
        PollLog();
        sum = (uint32_t)ad_fl + ad_fr;
        if ((float)sum >= ref_sum) { by_sensor = true; break; }   // 前の壁の値が届いた瞬間に曲がり始める
        ...(打ち切り)
    }
    Ev(LOG_EV_FRONT_TRIG, App_GetTargetDistance() - start, (float)sum, by_sensor ? 1.0f : 0.0f, 0.0f, 0.0f);
    return true;
}
```

- 距離で決めた曲がり始め(境界 + 前のオフセット)の前後 15mm の間で，FL + FR が閾値に届いた瞬間に曲がり始めます．届かなければ範囲の終わりで曲がり始めます．
- 閾値は「正しい曲がり始めの位置で見える FL + FR」で，前のオフセットの調整分に合わせて計算します: `400 + 4.5 × 前の調整分`(500mm/s で 373．5.5 の表)．
- 結果はイベント `FRONT_TRIG`(diff，sum，by_sensor)に残ります．
- 範囲の手前の端は境界の約 9mm 手前です．そこより前に「曲がる」と決めておくため，壁を境界の 12mm 手前で読みます(3.6)．
- 最短走行では今は使っていません(`FAST_FRONT_ENABLE` = 0．6.5.6)．

#### 7.7.3 尻当て(向きと位置の基準を取り直す)

```c
static bool SetPosition(DrivePos *dp) {
    Ev(LOG_EV_SETPOS, 0.0f, ...);
    App_SetWallControl(false);
    App_SetWallPush(true);                         // 向きと位置の補正を止め、PI の出力を ±4V に
    App_SetTargetVelocity(-SEARCH_SETPOS_BACK_V_MM_S);   // 100mm/s で下がる
    DelayWatching(SEARCH_SETPOS_BACK_MS);          // 1200ms(真ん中から壁まで約 40mm．残りは押し当てる)
    App_SetTargetVelocity(0.0f);
    App_ControlLoop_SetEnabled(false);
    App_SetWallPush(false);
    DelayWatching(SEARCH_SETPOS_SETTLE_MS);        // 100ms
    App_ControlLoop_SetEnabled(true);              // ここ(壁に当たった所)が目標の距離0、今の向きが目標の向き
    dp->ref_mm = SEARCH_SETPOS_FRONT_MM;           // 40mm 進んで真ん中で止まる
    StartStraightTo(dp->ref_mm, 0.0f);
    if (!WaitMotionDone()) return false;
    dp->at_center = true;
    Ev(LOG_EV_SETPOS, 1.0f, ...);
    return true;
}
```

- 後ろの壁に押し当てると，機体は壁にそろいます．その間は向きと位置の補正を止め(`App_SetWallPush(true)`)，壁にそろう動きを打ち消さないようにします．
- 押し当てている間は，車輪が壁で止まって速さの偏差が残り続けるので，PI の出力の上限を ±4V(`SEARCH_SETPOS_PUSH_PID_MAX_V`)に下げます．上限なしでは 5V 近くまで上がり，電池が 6.8V まで下がって電圧低下のフェイルセーフになりました．上限に張り付けば積分も止まります(5.2)．
- 押し当てを始めた瞬間に PI の積分を捨てます．直前の超信地旋回で溜まった積分が残っていると，片側の車輪だけが前へ押し，壁にそろわなかったためです(2026-10-10)．
- 押し当てた後に制御を一度無効にしてから有効にし直すと，目標の距離が 0，目標の向きが今の向きになります．これが新しい基準です．

### 7.8 スラロームの制御

スラロームの間の制御は，直進と同じ仕組みのままです．違うのは目標の作り方だけです．

- 並進の目標の速さは，曲がる前の値をそのまま保ちます(`UpdateProfile` がスラロームでは並進を触らない)．
- 角速度の目標を台形で作り，その積分で迷路の軸 θ_axis がちょうど ±90°(180°)進みます．向きのループはそれに合わせます．
- FF には角速度と角加速度(× 1.5)が入ります．超信地旋回の横の摩擦は足しません．
- 壁の制御は使いません(曲がる区画)．
- 曲がる前後の直進の長さ(オフセット)は，選んだ速さで計算した形と滑りのモデルで決めます(5.5)．曲がり始めは前壁補正で合わせます(7.7.2)．

曲がり終わった後は，θ_axis が迷路の軸にぴったり向いているので，次の直進でそのまま迷路の軸に沿って走ります．

### 7.9 有効・無効・止まる

| 場面 | すること |
|---|---|
| 有効にする(`App_ControlLoop_SetEnabled(true)`) | STBY を High にしてからフラグを立てる．次の tick(有効になった瞬間)で PI の積分を捨てる．目標の向き・距離は無効の間ずっと今の値に合わせてあるので，そこが基準になる |
| 無効にする(`false`) | フラグを先に下ろしてから(割り込みが新たに `Motor_Drive` しないように)`Motor_Stop` → STBY を Low |
| 無効の間 | 割り込みは毎 tick `Motor_Stop`．台形も進めない．測る値(センサー・ジャイロ)とログは続ける |
| フェイルセーフ | 割り込みが毎 tick フラグを下ろして止め直し，指令を打ち切る(終わった扱い) |
| 止まっている(目標 0) | 向きと位置のループは効かせ続ける．`VELOCITY_STOP_RESET_MM_S` で積分を捨てる処理は，角度か位置の制御が有効なときは使わない(今は両方有効なので使っていない) |

### 7.10 ゲインと時定数の一覧

| ループ | 式 | ゲイン | 時定数(計算) | 周期 |
|---|---|---|---|---|
| 車輪の速さ(内側) | 電圧 = FF + Kp e + Ki ∫e | Kp 0.015 V/(mm/s)，Ki 0.0376 V/(mm/s)/s | 約 18ms(ω_c ≈ 55rad/s) | 1ms |
| 向き | Δω = K_θ e_θ + K_ω e_ω | K_θ 25 /s，K_ω 0.5 | 0.06s | 1ms |
| 位置 | Δv = K_pos e_s | K_pos 10 /s | 0.1s | 1ms |
| 壁の制御 | オフセット = −K e_wall (500/v) | 0.03 deg/AD(500mm/s) | 0.25〜0.42s(横のずれ．センサーの傾きの見積もりによる) | 1ms(切れ目は 2mm ごと) |
| 壁切れ補正 | 境界の位置 += c | ±20mm まで | 1回で直す | 壁が切れるたび |
| 前壁補正 | 曲がり始め = 閾値に届いた所 | ±15mm の範囲 | 1回で決める | 小回りのたび |
| 尻当て | 基準を取り直す | — | — | スタート・180°・ゴール |

内側(18ms) → 向き(60ms) → 位置(100ms) → 横のずれ(250〜420ms)と，外側ほど遅くしてあります．外側のループは「内側はすぐ目標に合う」とみなして設計しているので，この順は大事です．

### 7.11 調整のしかた(要約)

詳しい手順は `development_log.md` の 6 章に，実際にどのログのどこを見て値を決めたかはシミュレータの記事の 5 章にあります．考え方だけをまとめます．

1. **FF を合わせる**(`VELOCITY_FF_*`): 定常で走らせて2つの速さで電圧を測り，直線で近似する．その後，巡航中の I 項が 0 になるように詰める．加速度の項は，加速度を変えたログで加速中の I 項が比例するかを見る．
2. **寸法を合わせる**: 決めた距離を走らせて行き過ぎた割合でタイヤの直径を，超信地旋回でジャイロの角速度 ÷ ((v_R − v_L)/T) の比でトレッドを直す．
3. **ゲイン**: ステップで立ち上がりに I 項が溜まって行き過ぎるなら Kp を上げる．旋回中の向きのずれを見て K_θ を上げる(止まった後に揺れない範囲で)．
4. **壁センサー**: SENSOR_LOG で壁あり / なしを測ってしきい値を真ん中に．走りのログのスタート直後の値を `WALL_REF_*` に．
5. **補正の位置**: `EDGE_CORR`，`FRONT_TRIG` のイベントを見て `WALL_EDGE_POS_*`，`SLALOM_FRONT_REF_SUM_AT_PRE0` を合わせる．
6. **スラローム**: SLALOM の試験のログを turn_sim(MATLAB)に入れて，滑りの K と C を合わせる(シミュレータの記事)．

振動が出ても，閾値や不感帯で隠さず，ゲインで直すのが方針です(`development_log.md` 3.6 (5))．

---

## 8. 層のつながり

### 8.1 呼び出しの全体図

```
 ┌─ main.c(起動)─────────────────────────────────────────────────────────────────────┐
 │ FaultDiag_ReadAtBoot → MX_*_Init → ICM_Init/Calibrate → Motor_Init → App_ControlLoop_Init │
 │ → Battery_MeasureVoltageBlocking → SDCard_Mount → ModeUI_Select → TIM6 開始 → ModeUI_Run │
 └──────────────────────────────────────────────────────────────┬──────────────────────┘
                                                                │
 ════════════════ メイン(待ちのループ)═══════════════════════════▼═════════════════════
  app/mode_ui ──► app/search_run ─────┬──► logic/maze(SearchPlanner，Dijkstra，RunPath，MazePrint)
              │                       ├──► logic/control/slalom，logic/wall_sense
              ├──► app/*_test         ├──► app/control_loop の API(App_Start*，App_Get*，App_Set*)
              └──► app/sd_dump        ├──► app/logger(Logger_Stream*，Logger_Event)，app/run_log
                                      ├──► app/failsafe(FailSafe_IsTripped，Halt)
                                      └──► interface(Flash_*，LED_*，Button，global.h の ad_*)
 ════════════════ 割り込み(TIM6，1ms，優先度 0)════════════════════════════════════════
  interface/timer.c: HAL_TIM_PeriodElapsedCallback
    ├─► interface/sensor.c: Sensor_ReadAll ──────────────────► ad_*，vabt(global.h)
    ├─► app/control_loop.c: App_ControlTick
    │      ├─► interface: Encoder_GetDelta*，ICM_ReadGyro，Battery_GetVoltage，Motor_Drive/Stop/Disable
    │      ├─► logic: Odometry_Update，Kinematics_RobotToWheel，VelocityProfile_Step，WallControl_Update，VelocityPID_Update
    │      └─► app: FailSafe_Update，Logger_Event
    └─► app/logger.c: Logger_Sample(ControlDebug の値を写す)
 ════════════════ そのほかの割り込み ═════════════════════════════════════════════════
  SDIO(5)，DMA2 Stream3/6(6): HAL の SD の転送(app/logger が始めた DMA の終わり)
  SysTick(15): HAL_GetTick
  HardFault: interface/fault_diag.c(モーターを止め，記録してリセット)
```

**層の決まりがどう守られているか**:

| 決まり | 実際 |
|---|---|
| logic は HAL・interface を使わない | logic の include は `global.h`，`params.h`，logic のヘッダ，C の標準ヘッダだけ |
| logic はグローバル変数を使わない | 状態は引数の構造体．例外は迷路の計算の作業領域(ファイルの `static`．同時に呼ばない) |
| interface は上の層を呼ばない | 例外は `timer.c`(割り込みのコールバック)だけ |
| app だけが両方を使う | app は interface の関数を呼び，その結果を logic の型に詰めて logic を呼ぶ |
| 数値は `params.h` | 試験のモードの小さな値(試験の距離，待ち時間など)は各ファイルの `#define` にある |

### 8.2 割り込みとメインの受け渡しの決まり

割り込みはいつ入るか分からないので，同じ変数を2つの流れが触るときは，決まった形で受け渡します．
この種の不具合(書きかけの値を読むなど)は再現しにくいので，形を決めて守っています(`development_log.md` 3.6 (13))．

| 受け渡し | 向き | 形 | 例 |
|---|---|---|---|
| 動きの指令 | メイン → 割り込み | パラメータを全部書いてから，**最後にフラグを立てる**．割り込みは次の tick でフラグを見て取り込み，下ろす | `s_pending` + `s_start_pending`(`App_Start*`) |
| 設定のフラグ | メイン → 割り込み | `volatile bool` を1回書く(1つの値の書き込みは途中で割り込まれない) | `s_enabled`，`s_position_hold`，`s_wall_push`，`s_wall_ctrl_on` |
| 壁切れの知らせ | 割り込み → メイン | 割り込みは値を書いてから**最後に通し番号を進める**．メインは番号を読み，値を読み，また番号を読んで，同じなら使う(違えば読み直す) | `s_edge_seq`，`App_GetWallEdge` |
| 「0 にしてほしい」 | メイン → 割り込み | メインは頼みのフラグを立てて待つ．**0 にするのは割り込み**で，0 にしてからフラグを下ろす | `s_gyro_angle_reset_req`(`App_ResetGyroAngle`) |
| ゼロ点の測り直し | メイン ⇄ 割り込み | メインは合計と回数を 0 にしてから，**最後に残りの回数を書く**．割り込みが足し込み，0 になったらゼロ点を書く．メインは 0 になるまで待つ | `s_gyro_cal_ticks_left`(`App_RecalibrateGyroZ`) |
| イベント | どちらからでも → 割り込み | 入れる間だけ割り込みを止める(PRIMASK を保存して戻す)．順番待ち(32)に入れ，割り込みが1行に1つ取り出す | `Logger_Event`，`TakeEvent` |
| ログのブロック | 割り込み ⇄ メイン | 「いっぱい」の印 `s_blk_full` を割り込みが立て，メインが SD へ送り終えて下ろす．立っているブロックには割り込みは書かない | `SampleStream`，`Logger_StreamPoll` |
| 測った値 | 割り込み → メイン | 読むだけ(1つの値は一度に読める) | `ad_*`(`volatile`)，`App_GetTargetDistance()`，`App_GetGyroZ_dps()` |
| フェイルセーフ | 割り込み → メイン | 原因(`volatile`)が NONE 以外なら発動．一度書いたら変えない(ラッチ) | `s_cause`，`FailSafe_IsTripped` |
| 割り込みの中で待たない | — | 書けなければ捨てて数える．待つのはメインだけ | ブロックが両方いっぱい → `s_stream_dropped++` |

- 割り込みの中で `HAL_Delay` を使わないのは，SysTick の優先度が低くて進まないからでもあります(3.2)．
- 1つの変数を「書く」のは，できるだけ片方だけにしています．両方が書く変数(`s_enabled`，`s_target_mm_s` など)は，書く順番(先にフラグを下ろすなど)で食い違わないようにしています．
- 目標の距離 `s_pos_ref_mm` などは `volatile` ではありませんが，メインは別のファイルの関数(`App_GetTargetDistance()`)を通して読むので，呼ぶたびに読み直されます(リンク時の最適化を使っていないため)．

### 8.3 1区画の流れ(探索・スラローム)

探索で，区画の境界に近づいて「右に曲がる」と決まり，スラロームで曲がるまでの流れです．

```
 メイン(app/search_run.c)                         割り込み(app/control_loop.c，1ms)       logic
 ─────────────────────────────                    ──────────────────────────────────     ──────────
 GoToNextBoundary
   ref_mm += 180(次の境界)
   App_StartStraight(ref−12 まで, v, v_turn) ─────► 次の tick: UpdateProfile で台形
   WaitTargetDistanceEdge(ref−12)                   毎 tick: s_pos_ref_mm += v_ref × 1ms
     ├ PollLog(SD へ送る)                           壁の制御: θ_ref = θ_axis + オフセット ─► WallControl_Update
     └ EdgeCorr_Check ◄──── s_edge_seq ────────── 壁切れを見つけたら s_edge_seq++
          ref_mm += c，台形を引き直す ─────────────►
   ReadWalls: ad_* → WallSensorValues ──────────────────────────────────────────────────► WallSense_Judge
 SearchPlanner_Step(obs) ───────────────────────────────────────────────────────────────► WallMap_Observe
   (0〜3ms．その間も割り込みは走り続ける)                                                    Dijkstra_ComputeFrom
   ◄──────────────────────────────────────────────────────────────────────────── Action: TURN_RIGHT
 Record(STEP / STEP_INFO のイベント)  ──── Logger_Event ──► 次に記録する行の ev 列へ
 SlalomTurn
   start = ref_mm + pre
   WaitSlalomStart(start, 前の壁)
     範囲 start±15mm で ad_fl+ad_fr ≥ 閾値を待つ ◄─ ad_*(毎 tick)
   App_StartSlalom(−90°, ω, α) ───────────────────► 角速度の台形(並進はそのまま)
   WaitMotionDone ◄──────────────────────────── s_motion_done(曲がり終わり)
   ref_mm = 今 + post
   StartTurnStraightTo(ref_mm)
   WaitTargetDistance(ref−12) → ReadWalls → (次の区画)
```

- メインは「次にどこまで進むか」を割り込みに渡して待つだけです．走っている間の速さと向きの制御は，すべて割り込みが受け持ちます．
- 判断(logic)は境界ごとに1回呼ばれ，返ってきた `Action` をメインが動きに直します．
- ログは，割り込みが 5ms ごとに1行を写し，メインが待ちのループの中で SD へ送ります．

---

## 9. 1回の探索を追う

電源を入れてから，RUN → SEARCH で1回探索して終わるまでを，時間の順に追います(時間はだいたいの値)．

| 時刻(目安) | 流れ | 何が起きるか | 関数(層) |
|---|---|---|---|
| 0s | メイン | 起動．リセットの原因を読む，クロック，周辺の初期化 | `main`，`FaultDiag_ReadAtBoot`(interface) |
| 〜0.2s | メイン | ジャイロの初期化 | `ICM_Init`(interface) |
| 〜1.3〜2.3s | メイン | ジャイロのゼロ点(1,000 回．動かさない) | `ICM_CalibrateBlocking`(interface) |
| +1.5s | メイン | 電池の電圧を LED の棒グラフで 1.5 秒 | `Battery_MeasureVoltageBlocking`，`ModeUI_ShowBattery` |
| | メイン | SD をマウント | `SDCard_Mount`(interface) |
| | メイン | モードを選ぶ(RUN → SEARCH) | `ModeUI_Select`(app) |
| | メイン | **1ms の割り込みを始める**．ここから制御とセンサーの読み取りが 1ms ごとに動く(制御は無効のまま) | `HAL_TIM_Base_Start_IT` |
| | メイン | 地図・行き先・アルゴリズム・速さなどを選ぶ．スラロームの形を計算する | `SearchMenu_Run`，`ComputeSlalomOffsets`(app → logic) |
| t0 | メイン | 手かざし(FL > 350 が 50ms → 離す) | `ModeUI_WaitHandStartOrClick` |
| t0 + 0.5s | メイン + 割り込み | ジャイロのゼロ点を割り込みの中で 0.5 秒測り直す．向きを 0 に | `App_RecalibrateGyroZ`，`App_ResetGyroAngle` |
| t0 + 1s | メイン | ログのファイルを作り，32MB を確保して先頭(512 バイト)を書く | `PrepareStart`，`Logger_StreamBegin`(app → interface) |
| | メイン | 地図を初期化，プランナーを初期化 | `RunSearch`，`WallMap_Init`，`SearchPlanner_Init`(logic) |
| | メイン | 記録を始め，設定をイベントに残し，**制御を有効にする**(STBY High) | `StartRunBegin`，`App_ControlLoop_SetEnabled(true)` |
| | 割り込み | 有効になった最初の tick で PI の積分を捨てる．今の向き・距離 0 が基準 | `App_ControlTick` |
| 〜t0 + 6s | メイン | 右 90° → 尻当て → 左 90° → 尻当て(区画の真ん中・北向きにそろえる) | `StartSequence`，`Pivot`，`SetPosition` |
| | メイン | スタート区画の壁(左右あり・前なし)を渡して最初の指令をもらう | `SearchPlanner_Step`(logic) |
| | メイン | 半区画加速して最初の境界の 12mm 手前で壁を読む | `GoToNextBoundary` |
| | メイン + 割り込み | 境界ごとに: 壁を読む → 判断 → 動く(8.3)．ログは 5ms ごと | `SearchLoop` |
| | メイン | ゴール: 真ん中で止まる → 壁があれば尻当て → 180° → LED を全部点けて 1 秒 | `StopAtCenter`，`TurnBackAtGoal` |
| | メイン | 帰り(既知の区画のコストを上げて，まだ見ていない区画を通る) | `SearchPlanner_Step`(TO_START) |
| | メイン | スタート: 真ん中で止まる → 180° → 1 秒 → **制御を無効にする** | `SearchLoop` |
| 終わり | メイン | 地図を flash に書く(1〜2 秒．制御は無効) → `MAP_SAVED` のイベント | `FinishSearchRun`，`Flash_WriteUserData`(interface) |
| | メイン | 地図をログのイベントに入れる(約 0.2 秒) → ログを閉じる(残りを送って縮める) → LED を全部 0.5 秒 | `LogMap`，`EndRunLog`，`Logger_StreamEnd` |
| | メイン | 区画ごとの記録と迷路の絵を UART に出す | `PrintResult`，`MazePrint_Map`(logic) |
| | メイン | 次の手かざしを待つ(同じ設定でもう一度探索できる) | `SearchMenu_Run` |

この後に RUN → FAST(最短走行)を選ぶには，電源を入れ直します(モードは戻らない)．最短走行は flash に残した地図を読みます．
AUTO(自立賞)は，探索と最短走行・帰り道を，電源を入れ直さずに続けて走ります(6.5.7)．

---

## 10. ログ

### 10.1 ファイルの形式

SD に書くファイルは，すべてバイナリ(`.bin`)です．マイコンは数値を文字にせず，`float` をそのまま書きます(文字にすると遅く，大きさも数倍になるため)．CSV は PC が作ります．

**YLOG1**(RAM に貯めた記録を1つのファイルにする．試験のモード):

```
"YLOG1\n" "<列数>\n" "<列名0>,<列名1>,...<空白で埋める>\n"     ← ちょうど 512 バイト
float32(リトルエンディアン) × 列数 × 行数
```

**YLOG2**(走りながら流す．探索・最短走行など):

```
"YLOG2\n" "<列数>\n" "<列名0>,...,<列名n>\n" "<ブロックのバイト数>" "<空白>\n"     ← ちょうど 512 バイト
ブロック 0(24,576 バイト): uint32 "YBLK"，uint32 通し番号，uint32 行数，uint32 列数，float32 × 列数 × 行数，残りは使わない
ブロック 1
…
```

- ファイルの先頭を 512 バイトにそろえるのは，続くデータをセクタの区切りから DMA で書くためです(4.10)．
- ブロックの大きさは一定です．最後のブロックは途中までのことがあります．
- PC は「`YBLK` で，通し番号が続いている所」まで読みます．確保した 32MB の後ろの書かれていない所や，途中で電源が切れたときも，そこまでは読めます．

**UART で送るとき**(`Logger_Dump`．試験のモードでボタンを押す):

```
BIN_START\r\n <dir>\r\n <file>\r\n TIMESTAMP:<0|1>\r\n SIZE:<bytes>\r\n <列名>,...\r\n <float32 × 列数 × 行数> BIN_END\r\n
```

**SD の中の場所**: `<モードのフォルダ>/<名前>_NNNN.bin`(例 `search/search_0031.bin`，`search/fast_0012.bin`，`search/back_0005.bin`，`slalom/s90r_0004.bin`)．
SD_DUMP で送ったものは `sent/<元のパス>` に移します．番号は `.csv` / `.bin` / `sent/` をまたいで重ならないようにします．

### 10.2 列(探索・最短走行のログ．34 列)

`run_log.c` の `RunLog_Setup` が登録する列です．値は `ControlDebug`(6.1.1)から写します．

| 列 | 単位 | 中身 |
|---|---|---|
| `time_s` | s | 記録を始めてからの時間(記録した tick の数 × 1ms) |
| `target`，`target_acc` | mm/s，mm/s² | 並進の目標の速さ・加速度(台形) |
| `pos_ref`，`dist` | mm | 目標の距離，進んだ距離(左右の平均．どちらも有効にした時点が 0) |
| `pos_corr` | mm/s | 位置のループの補正 |
| `x_mm` | mm | オドメトリの x(車輪だけ) |
| `vl`，`vr` | mm/s | 実際の車輪の速さ |
| `vl_ref`，`vr_ref` | mm/s | 車輪の目標(外側の補正を含む．車輪のループに渡す値) |
| `pwm_l`，`pwm_r` | — | PWM(±4199) |
| `ff_l`，`ff_r` | V | FF |
| `i_l`，`i_r` | V | PI の I 項(Ki × 積分) |
| `omega_ref`，`gyro_z` | °/s | 目標の角速度，ジャイロの角速度 |
| `angle_ref`，`angle` | ° | 目標の向き，ジャイロを積分した向き(同じ基準) |
| `ang_corr` | °/s | 角度のループの補正 |
| `wall_ofs` | ° | 壁の制御のオフセット |
| `ad_l`，`ad_fl`，`ad_fr`，`ad_r` | — | 壁センサー |
| `vbat` | V | ならした電池の電圧 |
| `ev`，`ev_a`〜`ev_e` | — | イベントの番号と中身(なければ 0) |

試験のモードは，見たいものに合わせて列を選びます(例: VEL_PID は target，vl，vr，pwm，ff，i，vbat の 10 列 + time_s)．

### 10.3 イベント

番号と中身の名前は `Core/Inc/app/log_event.h` の1か所で決めます．PC の `get_log.py` と MATLAB の `yc.load_log` はこのファイルの「`LOG_EV_名前 = 番号, // a:名前 b:名前 ...`」の行を読み，CSV に `ev_text` 列(例 `STEP x=1 y=0 heading=0 walls=6 action=1`)を足します．

| 番号 | 名前 | 中身(a〜e) | 出す所 |
|---|---|---|---|
| 1 | `MODE` | mode | 走り始め(`StartRunBegin`，PARTY) |
| 2 | `RUN_TYPE` | type，kind | 走り始め．kind 0 探索(type 0 PIVOT，1 SMALL)，1 最短(0 PIVOT，1 SMALL，2 LARGE)，2 帰り道 |
| 3 | `HAND_START` | — | 走り始め |
| 4 | `CLICK` | — | PARTY を止めたとき |
| 5 | `GYRO_RECAL` | offset_lsb | 走り始め(測り直したゼロ点) |
| 6 | `CTRL_ENABLE` | on | `App_ControlLoop_SetEnabled` |
| 7 | `BOOT` | reset_flags，fault | 走り始め(リセットの原因，前に HardFault があったか) |
| 8 | `FAULT_PC` | pc_hi，pc_lo，lr_hi，lr_lo | 前に HardFault があったとき(32bit は上下 16bit に分ける) |
| 9 | `FAULT_REG` | cfsr_hi，cfsr_lo，hfsr_hi，bfar_hi，bfar_lo | 同上 |
| 10 | `WALL_CTRL` | on | `App_SetWallControl`(変わったとき) |
| 11 | `WALL_USE` | left，right | 壁の制御で使う側が変わったとき(割り込み) |
| 12 | `WALL_EDGE` | side，pos_ref，dist | 壁切れを見つけたとき(割り込み) |
| 13 | `EDGE_CORR` | side，corr，expected，edge_pos | 壁切れ補正(7.7.1) |
| 14 | `FRONT_TRIG` | diff，sum，by_sensor | 前壁補正(7.7.2) |
| 20 | `STRAIGHT` | dist，v_max，v_end，accel，decel | `App_StartStraight*` |
| 21 | `PIVOT` | angle，omega，alpha | `App_StartPivot` |
| 22 | `SLALOM` | angle，omega，alpha，v | `App_StartSlalom` |
| 23 | `MOTION_DONE` | motion(0 直進，1 超信地，2 スラローム) | 台形が終わったとき(割り込み) |
| 24 | `SET_VELOCITY` | v | `App_SetTargetVelocity` |
| 30 | `TURN_KIND` | kind(0 小回り，1 大回り 90，2 大回り 180，3 超信地)，right，pre，post | 曲がる前 |
| 31 | `SETPOS` | phase(0 始め，1 終わり) | 尻当て |
| 32 | `STOP_CENTER` | ref | 真ん中で止まる |
| 33 | `RUN_CMD` | index，run_type，halves | 最短走行・既知の区間の指令ごと |
| 34 | `ROUTE_CMD` | index，action，cells | 最短走行(PIVOT)の指令ごと |
| 40 | `STEP` | x，y，heading，walls(bit0 前，bit1 右，bit2 左)，action | 境界で判断したとき |
| 41 | `STEP_INFO` | plan_ms，l，fl，fr，r | 同上(計算の時間と壁センサーの値) |
| 42 | `PHASE` | phase(`SearchPhase`) | 探索の段階が変わったとき |
| 43 | `MAP_SAVED` | ok | 地図を flash に書いたとき |
| 44 | `ROUTE` | cost，est_s，count，type | 最短走行の始め |
| 45 | `MAP_CELLS` | index，w0〜w3 | 走りの終わり(地図を 8 区画ずつ) |
| 46 | `LONG_RUN` | index，part，step，v，v_turn | LONG_LOG |
| 47 | `FAST_PARAMS` | v，accel，small_v，type，decel | 最短走行の始め |
| 48 | `SEARCH_PARAMS` | v，turn_v，accel，slalom | 探索の始め |
| 49 | `KNOWN_RUN` | cells，commands，large，end_x，end_y | 既知の区間をまとめて走り始めたとき |
| 50 | `FAILSAFE` | cause，value | フェイルセーフで止まる前 |
| 51 | `TIMEOUT` | where(0 探索，1 最短) | 打ち切り |
| 52 | `SENSOR_SPIN` | x，y，heading，walls，phase | SEARCH_SPIN |
| 53 | `FAST_BAND` | band，no，total | FAST_BANDS |
| 54 | `SEARCH_MODE` | map，scope，algo | 探索の始め |

番号は増やすだけで，使っている番号は変えません(昔のログを読めるように)．

### 10.4 PC でログを読む

| ツール | 中身 |
|---|---|
| `tools/get_log.py` | UART で受け取る(`python tools/get_log.py COM5`)．SD_DUMP のファイルは `logs/<元のパス>` に，ロガーの送信は `logs/<dir>/<file>_<日時>.csv` に保存する．`.bin` は隣に同じ名前の `.csv`(`ev_text` 付き)も作る．`--bin2csv` で保存済みの `.bin` を CSV に．同じ名前で中身が違えば `_dupN` を付ける |
| `tools/sd_import.py` | PC に挿した SD カードのログ(`<dir>/` と `sent/<dir>/`)を `logs/<dir>/` に取り込み，CSV も作る(SD は読むだけ) |
| `tools/log_viewer.py`，`tools/matlab/log_viewer.m` | ログを見る GUI．時系列のグラフ，イベントの一覧(クリックでその時刻へ)，迷路の上の軌道と読んだ壁，再生 |
| `tools/matlab/plot_log.m` | ログを段に分けたグラフにする(複数のファイルを重ねられる) |
| `tools/matlab/+yc/load_log.m`，`tools/yuho_common.py` | `.bin` / `.csv` を読む部品(列名 → 列) |

使い方の詳細は `development_log.md` の 7 章と `tools/matlab/README.md` にあります．

---

## 11. 変数の置き場所

ファームウェアの中で，関数の外に置いた変数(ファイルの `static` と，外から見える変数)の一覧です．`control_loop.c` と `search_run.c` は 6.1.1，6.5.1 に書きました．

### 11.1 外から見える変数

| 変数 | 定義 | 宣言 | 中身 |
|---|---|---|---|
| `ad_r`，`ad_fr`，`ad_fl`，`ad_l`，`vabt` | `interface/sensor.c` | `global.h` | 壁センサーと電池の AD 値(割り込みが書く) |
| `hadc1`，`htim2`〜`htim8`，`hspi2`，`hsd`，`huart1`，`hdma_sdio_*` | CubeMX の `adc.c`，`tim.c` など | `adc.h`，`tim.h` など | HAL のハンドル(interface 層だけが使う) |
| `SDFatFS`，`SDPath` | `FATFS/App/fatfs.c` | `fatfs.h` | FatFs のドライブ |

### 11.2 ファイルの `static`(interface)

| ファイル | 変数 | 中身 |
|---|---|---|
| `encoder.c` | `s_last_l`，`s_last_r` | 前回読んだカウンタ |
| `gyro.c` | `s_offset` | 起動時のゼロ点 |
| `led.c` | `kDirectLeds[6]`(const) | 直結の LED のピン |
| `sdcard.c` | `s_mounted`，`s_file_open`，`s_file`，`s_written_total`，`s_clmt[64]`，`s_stream_*` | 4.10 |
| `fault_diag.c` | `s_record`(CCMRAM)，`s_boot` | HardFault の記録，起動時に読んだ内容 |

### 11.3 ファイルの `static`(logic．迷路の作業領域)

| ファイル | 変数 | 大きさ | 中身 |
|---|---|---|---|
| `dijkstra.c` | `s_q`(`PriorityQueue` と `BucketQueue` の `union`)，`s_use_bucket` | 約 5KB | Dijkstra のキュー(全部の `MazeSolver` で共有) |
| `step_map.c` | `s_queue[256]` | 512B | 足立法の幅優先探索のキュー |
| `run_path.c` | `s_turn[]`，`s_limit[]`，`s_item_cell[]`，(`RunPath_FromKnownRun` の中の)`route` | 約 1.5KB | 最短走行の指令を作る作業領域 |
| `time_dijkstra.c` | `s_straight_us`，`s_speed`，`s_turn_us`，`s_heap`，`s_heap_pos`，`s_heap_size`，`s_key` | 約 14KB | 時間 Dijkstra の作業領域(ファームウェアの app からは呼ばない) |

### 11.4 ファイルの `static`(app)

| ファイル | 変数 | 中身 |
|---|---|---|
| `failsafe.c` | `s_cause`，`s_trip_value`(volatile)，`s_vbat_filtered`，`s_vbat_initialized`，`s_low_voltage_ms`，`s_vel_err_ms`，`s_gyro_ms`，`s_low_voltage_enabled` | 6.2 |
| `logger.c` | `s_fields[40]`，`s_field_count`，`s_buffer[12288]`(48KB)，`s_state`，`s_sample_count`，`s_full`，`s_max_samples`，`s_decimation`，`s_duration_ms`，`s_tick_count`，`s_time_s`，`s_dir_name`，`s_file_name`，`s_include_timestamp` | 列と RAM の記録 |
| | `s_ev_fifo[32][6]`，`s_ev_head`，`s_ev_tail`，`s_ev_dropped`，`s_ev_row[6]` | イベント |
| | `s_stream`，`s_blk_active`，`s_blk_rows[2]`，`s_blk_full[2]`，`s_blk_max_rows`，`s_stream_dropped`，`s_next_write`，`s_writing`，`s_blk_seq`，`s_stream_failed`，`s_last_poll_ms`，`s_write_start_ms`，`s_write_max_ms`，`s_write_total_ms` | 流す方式 |
| | `s_header_buf[1024]` | 先頭の 512 バイトを組み立てる |
| `mode_ui.c` | `s_menus[]` ほか(const)，`s_preset`，`s_preset_count`，`s_preset_next`，`s_show_menu`，`s_show_values`，`s_show_name`，`s_show_unit`，`s_current_mode` | メニュー，ショートカット，表示中の項目，選んだモード |
| `sd_dump.c` | `s_paths[16][64]`，`s_chunk[512]` | ファイルの一覧，送るときのバッファ |
| `straight_test.c` | `s_v_max`，`s_accel` | 選んだ速さ・加速度 |
| `pivot_test.c` | `s_omega_dps` | 選んだ角速度 |
| `slalom_test.c` | `s_s90_v`，`s_turns[3]` | 選んだ小回りの速さ，3種の旋回の形 |

RAM の一番大きいものはロガーのバッファ(48KB)です．

---

## 12. `params.h` の値

`Core/Inc/params.h`(557 行)．値を変えた理由はファイルのコメントにあります．ここでは値と意味と使う所をまとめます(コミット `34f1d1c`)．

### 12.1 機体の寸法・エンコーダ・周期

| 名前 | 値 | 意味 | 使う所 |
|---|---|---|---|
| `WHEEL_DIAMETER_MM` | 23.81 | タイヤの実効の直径(ノギスでは 23.35．走った距離に合わせた) | `MM_PER_PULSE` |
| `ENCODER_PPR` | 4096 | モーター1回転のパルス | 〃 |
| `ENCODER_MULTIPLIER` | 4 | 4逓倍 | 〃 |
| `GEAR_PINION_T` / `GEAR_SPUR_T` | 13 / 42 | ギア | 〃 |
| `ENCODER_PULSES_PER_REV` | 式(≒ 52,933) | タイヤ1回転のパルス | `odometry.c`，`MODE_SELECT_PULSES_PER_STEP` |
| `MM_PER_PULSE` | 式(≒ 0.001413) | 1 パルスの距離 [mm] | `odometry.c` |
| `ENCODER_L_SIGN` / `ENCODER_R_SIGN` | +1 / −1 | 前に進むと増えるように | `odometry.c` |
| `TREAD_WIDTH_MM` | 64.75 | 実効のトレッド(設計 57.90．ジャイロに合わせた) | `kinematics.c` |
| `CONTROL_DT_S` | 0.001 | 制御の周期 [s](TIM6 と合わせる) | 制御のあちこち，`slalom.c` |
| `SECTION_MM` | 180 | 1区画 | 迷路の走り |

### 12.2 制御

| 名前 | 値 | 意味 |
|---|---|---|
| `VELOCITY_KP` / `KI` / `KD` | 0.015 / 0.0376 / 0 | 車輪の速さの PI [V/(mm/s)]，[V/(mm/s)/s] |
| `VELOCITY_PID_OUTPUT_MIN/MAX` | ∓8.4 | PI の出力の範囲 [V](`BATTERY_FULL_V`) |
| `VELOCITY_FF_FRIC_L/R` | 0.32 / 0.16 | 摩擦の FF [V] |
| `VELOCITY_FF_GAIN_L/R` | 0.00075 / 0.00050 | 速さの FF [V/(mm/s)] |
| `VELOCITY_FF_ACC_L/R` | 0.000275 / 0.000275 | 加速度の FF [V/(mm/s²)] |
| `PIVOT_FF_FRIC_CCW_L/R` | 0.57 / 0.69 | 超信地旋回(左回り)の横の摩擦 [V] |
| `PIVOT_FF_FRIC_CW_L/R` | 0.64 / 0.76 | 同(右回り) |
| `ANGULAR_CONTROL_ENABLE` | 1 | 向きのループを使う |
| `ANGULAR_KP` / `ANGLE_KP` | 0.5 / 25 | 角速度の P [−]，角度の P [1/s] |
| `ANGULAR_CORR_LIMIT_RAD_S` | 6.0 | 向きの補正の上限 [rad/s] |
| `ANGULAR_FF_ACC_SCALE` | 1.5 | 回転の加速度の FF の倍率 |
| `POSITION_CONTROL_ENABLE` | 1 | 位置のループを使う |
| `POSITION_KP` | 10 | 位置の P [1/s] |
| `POSITION_CORR_LIMIT_MM_S` | 200 | 位置の補正の上限 [mm/s] |
| `VELOCITY_STOP_RESET_MM_S` | 20 | 止まったら積分を捨てる速さ(角度・位置の制御が有効なら使わない) |
| `VELOCITY_VBAT_MIN_V` | 5.0 | 電圧 → duty の換算に使う電池の電圧の下限(0 で割らない) |

### 12.3 電池・ジャイロ・手かざし・フェイルセーフ・モード選択

| 名前 | 値 | 意味 |
|---|---|---|
| `ADC_VREF_V` / `ADC_FULL_SCALE` | 3.3 / 4095 | ADC の基準電圧(想定)・最大 |
| `BATTERY_DIVIDER_RATIO` | (33 + 20)/20 | 分圧の比 |
| `BATTERY_FULL_V` | 8.4 | 2S の満充電 |
| `BATTERY_IIR_ALPHA` | 0.1 | 電池の電圧のならし |
| `GYRO_SENSITIVITY_LSB_PER_DPS` | 16.4 | ±2000dps の感度 |
| `GYRO_Z_SIGN` | 1 | 反時計回りが正 |
| `GYRO_RECAL_MS` | 500 | 走る前にゼロ点を測り直す時間 |
| `SENSOR_START_THRESHOLD` / `SENSOR_START_HOLD_MS` | 350 / 50 | 手かざし(FL) |
| `FAILSAFE_LOW_VOLTAGE_V` / `_MS` | 7.0 / 500 | 電圧低下 |
| `FAILSAFE_VEL_ERR_MM_S` / `_MS` | 500 / 100 | 速度の偏差 |
| `FAILSAFE_GYRO_DPS` / `_MS` | 1500 / 10 | 角速度 |
| `MODE_SELECT_PULSES_PER_STEP` | タイヤ 1/4 周(≒ 13,233) | モードを1つ送る回転 |

### 12.4 壁

| 名前 | 値 | 意味 |
|---|---|---|
| `WALL_TH_L` / `WALL_TH_R` / `WALL_TH_FRONT_SUM` | 180 / 150 / 150 | 壁ありのしきい値(前は FL + FR) |
| `WALL_CONTROL_ENABLE` | 1 | 壁の制御を使う |
| `WALL_REF_L` / `WALL_REF_R` | 312 / 282 | 真ん中にいるときの L / R |
| `WALL_KP_DEG` | 0.03 | 壁の制御のゲイン [deg/AD](500mm/s のとき) |
| `WALL_KP_REF_V_MM_S` / `WALL_KP_MIN_V_MM_S` | 500 / 100 | ゲインを合わせた速さ / 下限 |
| `WALL_OFFSET_MAX_DEG` / `WALL_OFFSET_RATE_DPS` | 5 / 90 | オフセットの上限と変える速さ |
| `WALL_EDGE_STEP_MM` / `WALL_EDGE_DIFF` / `WALL_EDGE_HOLD_MM` | 2 / 15 / 40 | 切れ目・柱の横を見つけて使わない |
| `WALL_EDGE_CORR_ENABLE` | 1 | 壁切れ補正を使う |
| `WALL_EDGE_POS_L_MM` / `WALL_EDGE_POS_R_MM` | 78 / 83 | 壁が切れる所(境界から) |
| `WALL_EDGE_WINDOW_MM` / `WALL_EDGE_MAX_CORR_MM` / `WALL_EDGE_MIN_WALL_MM` | 30 / 20 / 30 | 使う範囲 / 1回の上限 / 切れる前に続いた壁の長さ |

### 12.5 迷路と探索

| 名前 | 値 | 意味 |
|---|---|---|
| `MAZE_SIZE` | 16 | 1辺の区画数 |
| `MAZE_START_X/Y` | 0 / 0 | スタート |
| `MAZE_GOAL_MAX` / `MAZE_GOAL_COUNT` / `MAZE_GOALS` | 9 / 4 / (7,7)(8,7)(7,8)(8,8) | ゴール |
| `MAZE_COST_STRAIGHT` / `TURN90` / `TURN180` | 1 / 7 / 50 | Dijkstra のコスト |
| `MAZE_COST_KNOWN_CELL_RETURN` | 3 | 帰りに既知の区画へ入るときの上乗せ |
| `SEARCH_V_MM_S` / `SEARCH_ACCEL_MM_S2` | 500 / 2000 | 探索の直進の既定 |
| `SEARCH_TURN_OMEGA_DPS` / `SEARCH_TURN_ALPHA_DPS2` | 180 / 1800 | 超信地旋回 |
| `SEARCH_TURN_WAIT_MS` / `SEARCH_GOAL_WAIT_MS` / `SEARCH_STEP_TIMEOUT_MS` | 100 / 1000 / 5000 | 待ちと打ち切り |
| `SEARCH_WALL_READ_BEFORE_MM` | 12 | 壁を境界のこれだけ手前で読む |
| `SEARCH_KNOWN_FAST_ENABLE` / `SEARCH_KNOWN_LARGE` / `SEARCH_KNOWN_MIN_MOVES` / `SEARCH_KNOWN_ACCEL_MM_S2` | 1 / 0 / 2 / 2000 | 既知の区間をまとめて走る |
| `SEARCH_SETPOS_BACK_V_MM_S` / `_BACK_MS` / `_SETTLE_MS` / `_PUSH_PID_MAX_V` / `_FRONT_MM` | 100 / 1200 / 100 / 4.0 / 40 | 尻当て |
| `SEARCH_LOG_DECIMATION` / `SEARCH_LOG_SAVED_LIGHT_MS` | 5 / 500 | ログの間隔，保存できたときの LED |
| `SEARCH_USE_TEST_GOAL` / `SEARCH_TEST_GOAL_COUNT` / `SEARCH_TEST_GOALS` | 0 / 1 / (1,0) | 試しの迷路のゴール(今は使わない) |

### 12.6 最短走行・旋回

| 名前 | 値 | 意味 |
|---|---|---|
| `FAST_V_MM_S` / `FAST_ACCEL_MM_S2` | 800 / 2000 | 最短走行の既定 |
| `FAST_DECEL_MAX_MM_S2` | 5000 | 減速度の上限(減速は滑りやすい) |
| `FAST_SMALL_V_MM_S` | `SLALOM_V_MM_S` | 小回りの速さの既定 |
| `FAST_LARGE90_V_MM_S` / `_OMEGA_DPS` / `_ALPHA_DPS2` / `_PRE_ADJ_MM` / `_POST_ADJ_MM` | 600 / 230 / 3000 / 0 / 0 | 大回り 90° |
| `FAST_LARGE180_V_MM_S` / `_ALPHA_DPS2` / `_PRE_ADJ_MM` / `_POST_ADJ_MM` | 500 / 3000 / 0 / 0 | 大回り 180°(ω は計算) |
| `SLALOM_V_MM_S` / `SLALOM_OMEGA_DPS` / `SLALOM_ALPHA_DPS2` | 500 / 450 / 8000 | 小回りの形(この速さのときの値) |
| `SLALOM_SLIP_K` / `SLALOM_SLIP_C_S` / `SLALOM_EXTRA_LAG_MM` | 0.0219 / 0.02 / 7.5 | 滑りのモデル |
| `SLALOM_PRE_ADJ_MM` / `SLALOM_POST_ADJ_MM` | 0 / 0 | 手で足す調整 |
| `SLALOM_FRONT_ENABLE` / `SLALOM_FRONT_REF_SUM_AT_PRE0` / `SLALOM_FRONT_SUM_PER_MM` / `SLALOM_FRONT_WINDOW_MM` | 1 / 400 / 4.5 / 15 | 前壁補正(探索) |
| `FAST_FRONT_ENABLE` | 0 | 前壁補正(最短走行．2026-10-11 に切った) |
| `RUN_ACCEL_MM_S2` / `RUN_VMAX_MM_S` / `RUN_V_SMALL90_MM_S` / `RUN_V_LARGE90_MM_S` / `RUN_V_LARGE180_MM_S` | 3000 / 2000 / 600 / 850 / 850 | `RunProfile_Default` の仮の値(maze_sim の既定．機体は `RunProfile_ForSpeeds` を使う) |

### 12.7 選べる速さ・連続走行・自立賞

| 名前 | 値 |
|---|---|
| `SPEED_SELECT_SEARCH_V_MM_S` | 300，400，500，600，800，1000，1200，1500 |
| `SPEED_SELECT_SEARCH_TURN_V_MM_S` | 300，400，500，600，700 |
| `SPEED_SELECT_STRAIGHT_V_MM_S` | 300，400，500，600，800，1000，1200，1400，1500 |
| `SPEED_SELECT_FAST_V_MM_S` | 600，800，1000，1200，1400，1500 |
| `FAST_ACCEL_FOR_SPEED_MM_S2` / `FAST_DECEL_FOR_SPEED_MM_S2` | 3000，3000，4000，5000，6000，8000 / 3000，3000，4000，5000，5000，5000 |
| `SPEED_SELECT_FAST_SMALL_V_MM_S` | 300，400，500，600，700 |
| `SPEED_SELECT_SLALOM_TEST_V_MM_S` | 300〜900(100 ごと) |
| `SPEED_SELECT_ACCEL_MM_S2` | 2000，3000，4000，5000，6000，8000，10000 |
| `SPEED_SELECT_PIVOT_OMEGA_DPS` | 180，360，540 |
| `SHORTCUT_*` | ショートカットの値(STRAIGHT_SWEEP の v / acc，SLALOM_SWEEP の low / high，LONG_LOG) |
| `LONG_LOG_REPEAT` / `LONG_LOG_SEARCH_V_MM_S` / `LONG_LOG_MIN_VBAT_V` / `LONG_LOG_RETURN_V_MM_S` / `LONG_LOG_PAUSE_MS` | 2 / 300〜600 / 7.5 / 500 / 2000 |
| `SLALOM_SWEEP_*`，`STRAIGHT_SWEEP_*`，`FAST_SWEEP_REPEAT`，`FAST_BAND_REPEAT` | くり返しの回数と待ち |
| `FAST_BANDS` | 6 つの速度帯: (800，3000，3000，400，SMALL)，(1000，4000，4000，500，SMALL)，(1200，5000，5000，600，SMALL)，(1200，5000，5000，600，LARGE)，(1400，6000，5000，600，LARGE)，(1500，8000，5000，600，LARGE) |
| `AUTONOMOUS_*` | 探索 往復・Dijkstra・600 / 500・2000，最短 1200・2000・2000・小回り 600・SMALL × 4 本，最後に全面探索 |
| `SENSOR_SPIN_*`，`SEARCH_SPIN_HOLD_MS` | 360°，45°/s，360°/s²，2ms ごとの記録 / 300ms |

---

## 13. 付録

### 13.1 関数の索引(`ファイル:行`)

**interface**: `HAL_TIM_PeriodElapsedCallback` timer.c:7 / `Sensor_ReadAll` sensor.c:27，`Sensor_ReadBatteryRawBlocking` sensor.c:77 / `Encoder_SyncDelta` encoder.c:15，`Encoder_GetDeltaL` :21，`Encoder_GetDeltaR` :28，`Encoder_GetCountR` :35 / `Motor_Init` motor.c:7，`Motor_Enable` :12，`Motor_Disable` :16，`Motor_Drive` :39，`Motor_Stop` :44 / `ICM_Init` gyro.c:10，`ICM_ReadGyro` :45，`ICM_CalibrateBlocking` :61 / `Battery_GetVoltage` battery.c:8，`Battery_MeasureVoltageBlocking` :12 / `Button_IsPressed` button.c:4 / `LED_SetShiftPattern` led.c:11，`LED_SetDirectPattern` :34 / `UART_WriteBytes` uart.c:8 / `Flash_WriteUserData` flash.c:36，`Flash_ReadUserData` :67 / `BSP_SD_GetCardState` sdcard.c:59，`SDCard_Mount` :81，`SDCard_OpenNewSequential` :129，`SDCard_Write` :161，`OffsetToSector` :240，`SDCard_StreamOpen` :278，`SDCard_StreamWrite` :306，`SDCard_StreamPoll` :317，`SDCard_StreamClose` :348，`SDCard_ListCsv` :437，`SDCard_MoveToSent` :484 / `FaultDiag_HardFault` fault_diag.c:49，`FaultDiag_ReadAtBoot` :96，`FaultDiag_Print` :119

**logic**: `Kinematics_WheelToRobot` kinematics.c:3，`Kinematics_RobotToWheel` :10 / `Odometry_Update` odometry.c:11 / `PID_Update` pid.c:8 / `VelocityPID_Init` velocity_pid.c:3，`VelocityPID_Update` :22 / `VelocityProfile_StartAD` velocity_profile.c:11，`VelocityProfile_Step` :25 / `WallControl_Update` wall_control.c:29 / `Slalom_ComputeShape` slalom.c:8，`Slalom_ScaleToSpeed` :30，`Slalom_SolveOmegaForSide` :43，`Slalom_SlipError90` :101，`Slalom_SmallTurnOffsets` :124 / `WallSense_Judge` wall_sense.c:3 / `CommandList_Push` command.c:9，`Action_Move` :31 / `WallMap_Init` wall_map.c:15，`WallMap_SetWall` :29，`WallMap_Observe` :63 / `StepMap_Compute` step_map.c:6 / `Compute` dijkstra.c:68，`Dijkstra_BuildRoute` :150 / `SearchPlanner_Init` search_planner.c:7，`FullUpdateTargets` :83，`SearchPlanner_Step` :117，`SearchPlanner_KnownRun` :168 / `RunProfile_ForSpeeds` run_path.c:36，`RunProfile_StraightTime` :174，`RunList_EstimateTime` :247，`BuildRun` :318，`RunPath_FromRoute` :393，`RunPath_FromKnownRun` :483 / `TimeDijkstra_Compute` time_dijkstra.c:222 / `MazePrint_Map` maze_print.c:47

**app**: `App_ControlLoop_Init` control_loop.c:101，`App_StartStraightAD` :126，`App_StartPivot` :139，`App_StartSlalom` :152，`UpdateWallEdge` :186，`UpdateProfile` :234，`App_ControlLoop_SetEnabled` :278，`App_RecalibrateGyroZ` :330，`VoltageToPWM` :356，`App_ControlTick` :384 / `FailSafe_Update` failsafe.c:50，`FailSafe_Halt` :120 / `Logger_Event` logger.c:121，`Logger_Start` :191，`SampleStream` :221，`Logger_Sample` :240，`Logger_SaveFile` :332，`Logger_StreamBegin` :352，`Logger_StreamPoll` :397，`Logger_StreamEnd` :441 / `RunLog_Setup` run_log.c:5 / `SelectIndex` mode_ui.c:280，`ModeUI_Select` :326，`ModeUI_SelectValueFrom` :345，`ModeUI_Run` :385 / `CheckFailSafe` search_run.c:169，`WaitTargetDistance` :184，`EdgeCorr_Check` :209，`StopAtCenter` :301，`SetPosition` :323，`TurnBackAtGoal` :364，`GoToNextBoundary` :439，`ComputeSlalomOffsets` :477，`WaitSlalomStartV` :511，`SlalomTurn` :542，`StartRunBegin` :632，`RunSearch` :678，`SearchLoop` :711，`PrepareStart` :821，`LogMap` :841，`FinishSearchRun` :893，`SearchMenu_Run` :955，`ComputeFastTurns` :1022，`FastStraightTo` :1067，`RunList_Drive` :1160，`RunFastSlalom` :1228，`RunFast` :1283，`PrepareFastRoute` :1331，`FastRun_Run` :1357，`ReturnToStart` :1431，`LongLogRun_Run` :1586，`FastSweep_Run` :1685，`FastBands_Run` :1757，`AutonomousRun_Run` :1816，`TryKnownRun` :1889

### 13.2 CubeMX が作るファイルに書き足した所

| ファイル | USER CODE の場所 | 中身 |
|---|---|---|
| `main.c` | Includes，Init，2，WHILE，3，4 | interface・app の include，`FaultDiag_ReadAtBoot`，起動の順番(2 章)，`ModeUI_Run`，フェイルセーフの確認，`__io_putchar` |
| `stm32f4xx_it.c` | HardFault_IRQn 0 | `FaultDiag_HardFault` へ飛ぶアセンブラ |
| `FATFS/Target/bsp_driver_sd.c` | (書き足していない) | `__weak` の関数を `interface/sdcard.c` で定義し直している |
| `STM32F405RGTX_FLASH.ld` | (手で直した) | FLASH を 896K に(セクタ 11 を地図に使う) |

`yuho.ioc` の設定(ピン・クロック・周辺)の変更とコードの生成は，ユーザーが CubeIDE で行います．

### 13.3 気づいた点(この記事を書くときにコードを読んで気づいたこと．直してはいない)

1. `interface/sensor.c` の ADC の rank のコメントのチャネルの番号(CH1，CH0，CH2，CH3)が，`adc.c` の設定(rank1 = CH2，rank2 = CH1，rank3 = CH3，rank4 = CH0)と違います．センサーの並び(R，FR，FL，L)はどちらも同じです．
2. `interface/encoder.c` の `Encoder_Init` はどこからも呼ばれていません(`main.c` が `HAL_TIM_Encoder_Start` を直接呼んでいる)．
3. 割り込みの中では SysTick が進まないので，`ICM_ReadGyro`(SPI)と `adc_next`(ADC)の HAL の待ちのタイムアウト(10ms)は時間切れになりません．ハードが応答しないと割り込みから戻らない作りです(起きたことは確認していない)．
4. `params.h` のコメントの「≈52935」(`ENCODER_PULSES_PER_REV`)は，`float` で計算すると 52,932.9 です．
5. `app/robot_state.h` は空で，`app/drive_sequence.h`・`app/search_sequence.h` はどこからも include されていません(6.8)．
6. 走りながら流すログには，SD の書き込みが記録の間隔より早く終わると起きる競合があります(plant_sim で見つかった．実機で起きるまで直さない方針．6.3.3)．
7. `main.c` のコメントでは起動時のジャイロのゼロ点の補正が「約 1.1 秒」ですが，`ICM_CalibrateBlocking(1000)` は1回ごとに `HAL_Delay(1)`(HAL の作りで 1〜2ms 待つ．続けて呼ぶと 2ms に近い)を呼ぶので，1〜2 秒かかるはずです(実機では測っていない．plant_sim の記録 6 では起動から走り出しまで約 2.3 秒)．

---

