#include "app/run_log.h"

#include "app/control_loop.h"

void RunLog_Setup(const char *dir, const char *file, uint32_t decimation) {
    const ControlDebug *d = App_GetControlDebug();

    Logger_Init();
    Logger_SetDirName(dir);
    Logger_SetFileName(file);

    // 並進
    Logger_AddField("target", &d->target_mm_s);
    Logger_AddField("target_acc", &d->target_acc);
    Logger_AddField("pos_ref", &d->pos_ref);
    Logger_AddField("dist", &d->dist_mm);
    Logger_AddField("pos_corr", &d->pos_corr);
    // 補正を受けない推定の位置と、補正の量(2026-11-05 に x_mm・vl_ref・vr_ref・f_ff と入れ替えた。列の上限のため)
    Logger_AddField("est_x", &d->est_x_mm);
    Logger_AddField("est_y", &d->est_y_mm);
    Logger_AddField("wall_ofs", &d->wall_ofs_deg);
    Logger_AddField("corr_along", &d->corr_along_mm);
    // 車輪
    Logger_AddField("vl", &d->vl);
    Logger_AddField("vr", &d->vr);
    Logger_AddField("pwm_l", &d->pwm_l);
    Logger_AddField("pwm_r", &d->pwm_r);
    Logger_AddField("ff_l", &d->ff_l);
    Logger_AddField("ff_r", &d->ff_r);
    Logger_AddField("i_s", &d->i_s);
    Logger_AddField("fb_s", &d->fb_s); // 並進の FB 全体(P + I)。吸引でモデルが足りない分を見る(2026-12-12。これで 42 列)
    Logger_AddField("fan_duty", &d->fan_duty); // 吸引ファンのデューティ[%](電圧一定で電池に合わせて動く。2026-12-12。43 列)
    // 回転
    Logger_AddField("omega_ref", &d->target_omega_dps);
    Logger_AddField("gyro_z", &d->gyro_z_dps);
    Logger_AddField("angle_ref", &d->angle_ref_deg);
    Logger_AddField("angle", &d->angle_deg);
    Logger_AddField("fb_d", &d->fb_d);
    Logger_AddField("lat_err", &d->lat_err_mm);
    // 前後のずれと、横のずれの FB が足したずらし Δθ(2026-11-29)。pos_corr は上限 200mm/s、lat_ofs は上限 3°・
    // レート 30dps で張り付くので、元のずれとずらしの両方を見て、飽和に当たっているかを見分ける。これで 41 列
    Logger_AddField("along_err", &d->along_err_mm);
    Logger_AddField("lat_ofs", &d->lat_ofs_deg);
    // 壁センサー・電池
    Logger_AddField("ad_l", &d->ad_l);
    Logger_AddField("ad_fl", &d->ad_fl);
    Logger_AddField("ad_fr", &d->ad_fr);
    Logger_AddField("ad_r", &d->ad_r);
    Logger_AddField("vbat", &d->vbat);
    // 6軸(ログに残すだけ。ジャイロ Z は gyro_z)
    Logger_AddField("acc_x", &d->acc_x);
    Logger_AddField("acc_y", &d->acc_y);
    Logger_AddField("acc_z", &d->acc_z);
    Logger_AddField("gyro_x", &d->gyro_x_dps);
    Logger_AddField("gyro_y", &d->gyro_y_dps);
    // イベント
    Logger_AddEventFields();

    Logger_SetDecimation(decimation);
}
