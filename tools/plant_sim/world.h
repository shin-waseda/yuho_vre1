#ifndef WORLD_H_
#define WORLD_H_

// 迷路の形(記録 2 の案7、案8)。
// 座標(迷路の座標): 原点はスタートの区画の南西の柱の中心。x 東、y 北 [mm]。区画 (cx, cy) の真ん中は
// (cx×180 + 90, cy×180 + 90)。機体の向き θ は x 軸(東)から反時計回り(北が 90°)。
// 壁は柱と柱の間の厚さ 12mm の板、柱は 12mm 角(docs/plant_sim_design.md 1.6)。柱は全部の格子点にある。

#include <stdbool.h>
#include "logic/maze/wall_map.h"
#include "plant.h"

#define WORLD_SECTION_MM  180.0
#define WORLD_WALL_HALF   6.0   // 壁の厚さの半分(柱の半分も同じ)

void World_SetTruth(const WallMap *truth);
const WallMap *World_Truth(void);

// (ox, oy) から向き dir[rad] へ光線を飛ばし、max_mm までに当たる壁・柱の面を探す。
// 当たれば true。*dist に距離、*cos_inc に面の法線と光線のなす角の cos(正面から当たると 1)。
bool World_Raycast(double ox, double oy, double dir, double max_mm, double *dist, double *cos_inc);

// 機体と壁・柱の接触(記録 10、記録 22)。機体の外形が壁にめり込んでいたら外へ押し戻す。
// 後ろの面だけが当たっているとき(尻当て)は、壁にそろう向きへ少し回す。
// それ以外の面(横・前の角)が当たったときは、当たった点が壁に食い込む向きの速さを、機体の回転への力積で止める
// (跳ね返り p->contact_e、壁に沿ってこする摩擦 p->contact_mu。機体の回転の慣性は Plant_YawRadius2)。
typedef enum {
    CONTACT_NONE = 0,
    CONTACT_REAR,   // 後ろの面(尻当て。走りの一部)
    CONTACT_OTHER,  // それ以外(衝突)
} ContactKind;
ContactKind World_ResolveContact(PlantState *s, const PlantParams *p);

// 機体の外形(機体の座標。x 前、y 左)。表示用。
int World_RobotOutline(const double (**pts)[2]);

#endif
