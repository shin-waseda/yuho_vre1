## 機体・モータのパラメータ

| 記号 | 意味 | 単位 | 値 |
| --- | --- | --- | ---: |
| `R` | モータ端子間抵抗 | Ω | 1.07 |
| `R_on` | モータドライバの出力オン抵抗 | Ω | 0.5 |
| `L` | モータ端子間インダクタンス | H | 1.7×10⁻⁵ |
| `Ke` | 逆起電力定数 | V·s/rad |  1.977×10⁻³ |
| `Kt` | トルク定数 | N·m/A | 1.98×10⁻³ |
| `Jm` | ロータ慣性 | kg·m² |  6.0×10⁻⁸ |
| `G` | ギア比 | — | 3.231 |
| `r` | 車輪半径 | mm | 11.75 |
| `d` | トレッド幅 | mm | 57.90 |
| `m` | 質量 | g | 127 |
| `I` | ヨー軸まわりの慣性 | kg·m² | — |
| `N` | エンコーダの1回転あたりのパルス数 | — | 4096 |
| 逓倍 | エンコーダモードの逓倍 | — | ×4 |
| 分圧比 | `Vol_Check` の分圧比 | — | 2.65 |
| `T_s` | TIM6の周期 | s | 0.001 |
| `f_PWM` | PWM周波数 | Hz | 20,000 |

### 設定根拠
- モータ端子間抵抗: データシート
- モタドラの出力音抵抗: 0.5 Ω(typ)，VM ≥ 5 V　データシートより
- モータ端子間インダクタンス: データシート
- 逆起電力定数: データシート
- トルク定数: データシート
- ロータ慣性: データシート
- ギア比: `13 / 42 = 3.231`（ピニオン／スパー）
- 車輪半径: 車輪径 `23.5 mm` の半分
- トレッド幅: 設計値
- エンコーダの1回転あたりのパルス数: データシート参照
- エンコーダ: TIM4とTIM8はどちらも `TIM_ENCODERMODE_TI12`。フィルタは`0`
- 分圧比: `(33 + 20) / 20 = 2.65`
- TIM6周期: HSI `16 MHz`、PLLM=`16`、PLLN=`336`、PLLP=`2`でシステムクロックは`168 MHz`。APB1は`÷4`のため、TIM6のクロックは`84 MHz`。`84 MHz / 84 / 1000 = 1 kHz`（周期`1 ms`）
- PWM周波数: クロックは`84 MHz`、PSC=`0`、ARR=`4199`。`84 MHz / (0 + 1) / (4199 + 1) = 20 kHz`

** データシートより
- 無負荷回転数       │ 14000 min⁻¹
- 摩擦トルク         │ 0.2 mNm
- 機械的時定数       │ 16 ms

## 計算値

### エンコーダ1カウントあたりの移動距離

車輪が1回転すると進む距離は円周`2πr`です。エンコーダの分解能とギア比を考慮すると、1カウントあたりの移動距離は次の式で求められます。

$$
\Delta x = \frac{2\pi r}{N \times \text{逓倍} \times G}
$$

`r = 11.75 mm`、`N = 4096`、逓倍`= 4`、`G = 3.231`を代入すると、

$$
\Delta x
= \frac{2\pi \times 11.75}{4096 \times 4 \times 3.231}
= 0.0013939288702220676\ \mathrm{mm/count}
\approx 1.39 \times 10^{-3}\ \mathrm{mm/count}
$$

## 並進方向のモータモデル

車輪の並進速度を`v`、モータにかける電圧を`V`とする。

### 車輪とモータの角速度

車軸の角速度`ω_w`は、車輪半径`r`を使う。

$$
\omega_w = \frac{v}{r}
$$

ギア比`G`は「モータ軸の角速度／車軸の角速度」。そのため、モータ軸の角速度`ω_m`は

$$
\omega_m = G\omega_w = G\frac{v}{r}
$$

`G = 3.231`、`r = 11.75 mm`を代入すると、

$$
\omega_m = \frac{3.231v}{11.75}
$$

### 電圧と電流

モータの端子電圧は、抵抗による電圧降下と逆起電力の和として表せます。

$$
V = Ri + K_e\omega_m
$$

ここで、`R`はモータ端子間抵抗、`i`は電流、`Ke`は逆起電力定数（`V·s/rad`）です。`Ke`にモータ軸の角速度`ω_m`をかけると、逆起電力の電圧になります。式を電流`i`について解くと、

$$
i = \frac{V - K_e\omega_m}{R}
$$
$$
i = \frac{V -1.977*10^{-3} * \frac{3.231v}{11.75} }{1.57} 
$$

低速では逆起電力が小さいため電流が流れやすく、高速では逆起電力が大きくなるため電流が流れにくくなります。

### 電流とトルク

トルク定数`Kt`は、モータ電流に対して生じるトルクの比率です。モータのトルク`τ_m`は次のように表せます。

$$
\tau_m = K_t i
$$

減速比Gより，車軸でのトルク$` \tau_w `$は，モータ軸のトルクのG倍になる．よって，
$$
\tau_w = G \tau_m = G K_t i
$$

車輪の回転力を機体の推進力にするには，半径`r`をかければよい．$\tau = F r$
よって，推進力`F`は
$$
F = \frac{\tau_ w}{r} = \frac{GK_t i}{r}
$$

## 2輪の運動方程式
同じ電圧`V`を左右にかけているため，左右のタイヤから推進力が伝わっている．よって，機体全体の推進力$F_total$は，
$$
F_{total} = 2F = 2\times\frac{G K_t i}{r}
$$
運動方程式$m \frac{dv}{dt} = F$に代入すると
$$
m \frac{dv}{dt} = \frac{2 G K_t i}{r}
$$
ここに，電流`i`である$i = \frac{V - K_e\omega_m}{R}$を代入すると，
$$
m \frac{dv}{dt} = \frac{2 G K_t}{r} \cdot \left( \frac{V - K_e \frac{G v}{r}}{R} \right)
$$
係数の`R`を前に出すと

$$
m \frac{dv}{dt} = \frac{2 G K_t}{r R} \left( V - \frac{K_e G v}{r} \right)
$$
となる．かっこの中を見ると
$$
( V - \frac{K_e G v}{r} )
$$
となり，電圧`V`に依存する推進力と，速度`v`と逆起電力`K_e`に比例する減速するための力となる．これを，粘性抵抗という．粘性抵抗とは速度 $v$ が上がるにつれて大きくなり、加速を邪魔する力である．
ようは．
$$
m \frac{dv}{dt} = 
\underbrace{\frac{2 G K_t}{r R} V}_{\text{① 印加電圧による加速}}
 - \underbrace{\frac{2 G^2 K_t K_e}{r^2 R} v}_{\text{② 速度に比例する粘性抵抗}}
$$



## 運動方程式の変換
運動方程式は，
$$
m \frac{dv}{dt} = \frac{2 G K_t}{r R} V - \frac{2 G^2 K_t K_e}{r^2 R} v
$$
これの`v`を左辺に移項し
$$
\left(\frac{2 G^2 K_t K_e}{r^2 R}\right) v + m \frac{dv}{dt} = \left(\frac{2 G K_t}{r R}\right) V
$$
両辺を $v$ の係数である $\frac{2 G^2 K_t K_e}{r^2 R}$ で割ると

$$
\frac{\frac{2 G^2 K_t K_e}{r^2 R}}{\frac{2 G^2 K_t K_e}{r^2 R}} v + \frac{m}{\frac{2 G^2 K_t K_e}{r^2 R}} \frac{dv}{dt} = \frac{\frac{2 G K_t}{r R}}{\frac{2 G^2 K_t K_e}{r^2 R}} V 
\\
v + \left( \frac{m r^2 R}{2 G^2 K_t K_e} \right) \frac{dv}{dt} = \left( \frac{2 G K_t}{r R} \cdot \frac{r^2 R}{2 G^2 K_t K_e} \right) V
\\
v + \left( \frac{m r^2 R}{2 G^2 K_t K_e} \right) \frac{dv}{dt} = \left( \frac{r}{G K_e} \right) V
$$
$$
\left( \frac{m r^2 R}{2 G^2 K_t K_e} \right) \frac{dv}{dt} + v = \left( \frac{r}{G K_e} \right) V
$$
となる．これを制御系における一次遅れの標準形の形と合わせる．
$$
\left( \frac{m r^2 R}{2 G^2 K_t K_e} \right) \frac{dv}{dt} + v = \left( \frac{r}{G K_e} \right) V
$$
一次遅れ係の標準形:
$$
\tau \frac{dv}{dt} + v = K V
$$
となる．
時定数`$\tau$`が
$$
\tau = \frac{m r^2 R}{2 G^2 K_t K_e}
$$
ようは，質量`m`や抵抗`R`が大きいと応答が遅くなる($\tau$が大きい)．
ギア比`G`やトルク定数`K_t`が大きいと応答が速くなる($\tau$が小さい)．

システムゲイン`K`は，電圧 $1\text{ V}$ あたり何 $\text{m/s}$ 出せるか最高速度の変換倍率である．
定常状態$\frac{dv}{dt} = 0$ の時，
$$
\tau \underbrace{\frac{dv}{dt}}_{= 0} + v_{\text{max}} = K V
$$
すると、左辺第1項が消えてる
$$
v_{\text{max}} = K V
$$
ここで、システムゲイン $K$ の中身（$K = \frac{r}{G K_e}$）を代入すると：
$$
v_{\text{max}} = \left( \frac{r}{G K_e} \right) V
$$
となり，最高速度が導出できる．

この時，システムゲイン`K`は`m`に依存しないため，タイヤを空転させた状態でも`K`は変わらない．

## 回転方向のモータモデル
モータにかける電圧を左に `+V`，右に `−V`とする．機体が開店する角速度を`$\omega$`とする．

回転中心から車輪までの距離はトレッド幅`d`より旋回半径は$ \frac{d}{2} $となる．機体が 角速度$\omega$で回転しているとき，車輪速度`v_w`は，$円周上の速度 = 半径 \times 角速度$より，
$$
v_w = (\frac{d}{2} )\omega
$$
となる．車輪速度`v_w`とモータ軸`\omega_m`との関係より，
車輪の角速度`\omega_w`は，
$$
\omega_w = \frac {v_w}{r} = \frac{d \omega}{2r}
$$
となる．

モータの端子間電圧`V`は，抵抗による電圧降下と逆起電力の和として表せる。

$$
V = Ri + E
$$

逆起電力はモータ軸の角速度$ \omega_m $に比例する($ E = K_e \omega_m $)．先ほどの $\omega_m = \frac{G d \omega}{2 r}$を用いると，

$$E = K_e \left( \frac{G d \omega}{2 r} \right)$$

電流`i`についてとくと，

$$
V = Ri + E\\
Ri = V - E \\
i = \frac{V - E}{R}\\
$$
となり，`E`を代入すると

$$
i = \frac{V - K_e \left( \frac{G d \omega}{2 r} \right)}{R}
$$

これは，機体の角速度`$\omega$`が早くなると車輪の周速$\frac{d}{2}\omega$が増し逆起電力`E`が大きくなる．これにより，モータに流れる電流`i`が減少していく．

1輪あたりが発生する力`F`について，
回転中心から車輪までの距離$\frac{d}{2}$で`F`の力で機体が押されるため，機体のトルク$\tau_{wheel}$は，

$$
\tau_{wheel} = F \times \frac{d}{2}\\
$$

となり，電流とトルクの関係より，

$$
\tau_{wheel} = ( \frac{G K_t i}{r} ) \times \frac{d}{2}
$$

旋回において，左輪に `+V`かけているとき，右輪に`-V`をかけている．よって，合計トルク$N_{total}$は2倍になり，

$$
N_{total} = 2 \times \tau_{wheel} \\
= 2 \times  ( \frac{G K_t i}{r} ) \times \frac{d}{2}\\
= \frac{dGK_t i}{r}
$$

機体全体の慣性モーメント`J`を解く．回転の運動方程式は，

$$
J \frac{d\omega}{dt} = N_{total}
$$

に，全トルク$N_{total} = \frac{dGK_t i}{r}$と電流$i = \frac{V - K_e \left( \frac{G d \omega}{2 r} \right)}{R}$を代入すると

$$
J \frac{d\omega}{dt} = \frac{dGK_t i}{r}\\
= \frac{dGK_t }{r}\times \frac{V - K_e \left( \frac{G d \omega}{2 r} \right)}{R}\\
= \frac{d G K_t}{rR} \times \left(V - \frac{K_e G d\omega}{2r}\right)
$$

右辺を展開して角速度$\omega$の項を左辺へ移行すると

$$
J \frac{d\omega}{dt} + \frac{dGK_t}{rR}\frac{K_e G d\omega}{2r} = V\frac{dGK_t}{rR}\\
J\frac{d\omega}{dt} + \frac{d^2G^2K_tK_e}{2r^2R}\omega = V\frac{dGK_t}{rR}
$$

両辺を$\omega$の係数$\frac{d^2G^2K_tK_e}{2r^2R}$で割ると，回転運動の一次遅れ標準形が得られる．

$$
\left( \frac{2 J r^2 R}{d^2 G^2 K_t K_e} \right) \frac{d\omega}{dt} + \omega = \left( \frac{2 r}{d G K_e} \right) V
$$

それぞれの係数を時定数$\tau$とゲイン$K_{rot}$とすると，

$$
\tau_{\text{rot}} \frac{d\omega}{dt} + \omega = K_{\text{rot}} V
$$

よって，モデルは，

|項目|直進モデル|回転モデル|
|---|---|---|
|状態変数|速度 v|角速度 ω
|慣性パラメタ|質量 m|慣性モーメント I
|等価代表長|1|トレッド幅の半分 $\frac{d}{2}$
|時定数 τ|$τ_{trans}​ = \frac{mr^2R}{2G2K_t​K_e​}$​|$\tau_{\text{rot}} = \frac{2 I r^2 R}{d^2 G^2 K_t K_e} = \frac{I r^2 R}{2 \left(\frac{d}{2}\right)^2 G^2 K_t K_e}$
|ゲイン K|$K_{\text{trans}} = \frac{r}{G K_e}$​|$K_{\text{rot}} = \frac{2 r}{d G K_e} = \frac{r}{\left(\frac{d}{2}\right) G K_e}$

としてみると，直進モデルの質量`m`を`I`にし，スケールを$\frac{d}{2}$ したものが回転モデルであるとわかる．

なるほど？ロータ慣性ってものがあるんだ．
モータ自身もコイルや金属軸があるから重さや廻りにくさや止めやすさ，つまり慣性が存在するのか．ほーんモータの慣性モーメント$J_m$が，ロータ慣性っつうのか．

モータ自身の回転軸慣性$J_m$も一緒に加えて考えるのか．てことは，慣性として足してあげりゃいいのか．違った．

>モータ軸の回転数と車輪の回転数はギア比 $G$ のおかげで異なります。運動エネルギーの観点から見ると、回転運動のエネルギーは $\frac{1}{2} J \omega^2$ です。
モータ軸は車輪（速度 $v$）に比べて $G$ 倍高速で回る ため、エネルギーとしては $G^2$ 倍（二乗）効いてきます。

らしいので，

直進の場合，モータ2台分を$\times 2$でロボットの質量`m`に加えてあげると，

$$
m_{\text{total}} = m + \underbrace{2 \cdot J_m \cdot \frac{G^2}{r^2}}_{\text{2台のモータ軸を直進質量に換算した値}}
$$

となる．回転の場合も，モータ2台分を慣性モーメント`J`に足してあげると，

$$
I_{\text{total}} = I + \underbrace{2 \cdot J_m \cdot \frac{G^2 \left(\frac{d}{2}\right)^2}{r^2}}_{\text{2台のモータ軸を旋回慣性モーメントに換算した値}}
$$

## 値を代入して数字を算出する．

並進ゲイン
$$
K_{\text{trans}} = \frac{r}{G K_e}\\
= \frac{0.01175}{3.231 × 1.977×10⁻³}\\
 = \frac{0.01175}{ 6.388×10⁻³} ~ 1.84   m/(s·V)
$$

摩擦がない状態では$1V$当たり$1.84m/s$である．

並進時定数は，

$$
\tau = \frac{m r^2 R}{2 G^2 K_t K_e}\\
= \frac{0.127\times 1.381×10⁻⁴ \times 1.57}{2 × 10.439 × (1.98×10⁻³ × 1.977×10⁻³)}\\
= 2.65 \times 0.127 = 0.337 \mathrm{s}
$$
となる．

ロータ慣性は，