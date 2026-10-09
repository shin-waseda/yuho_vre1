# 壁センサーのモデルを合わせる(MATLAB)

`docs/plant_sim_design.md` 記録 13・14 の計算．Optimization Toolbox は使わない(`fminsearch` と `\` だけ)．

```matlab
cd tools/plant_sim/analysis
R = fit_sensor_spin('M:/User/STM32CubeIDE/workspace_1.19.0/yuho/logs/search/spin_0001.bin');      % 8 行ごと，5 回
R = fit_sensor_spin(path, 4, 5);   % 4 行ごと(細かいが遅い)
```

- SEARCH_SPIN のログ(`LOG_EV_SENSOR_SPIN` = 52)を区画ごとに分け，光線の幾何(`world.c` と同じ)で各時刻のセンサーの距離と角度を求める．
- モデル `AD = b + k exp(−d/λ) (cos φ)^m` の係数と，区画ごとの置いた位置と向きのずれを交互に合わせる．
  λ と m は `fminsearch`，b と k はそのたびに最小二乗で直接解く．
- 最後に `sensor_model.c` に貼る値を表示する．
- `tools/matlab`(`yc.load_log`)を読む．
- `fit_sensor_spin_result.txt`: 2026-10-09 の実行の出力(`spin_0001.bin`，8 行ごと，5 回)．

記録 13 では同じ計算を Python で行い，同じ結果になった(記録 14)．Python のスクリプトは MATLAB に移したので消した．
