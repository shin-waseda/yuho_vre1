#include "world.h"

#include <math.h>
#include <string.h>

static WallMap s_truth;

void World_SetTruth(const WallMap *truth) {
    s_truth = *truth;
}

const WallMap *World_Truth(void) {
    return &s_truth;
}

// ---- 壁と柱を軸にそろった四角(AABB)として並べる ----
typedef struct {
    double x0, y0, x1, y1;
} Box;

static bool HasWall(int cx, int cy, Direction d) {
    if (cx < 0 || cy < 0 || cx >= MAZE_SIZE || cy >= MAZE_SIZE) return false;
    MazePos p = { (uint8_t)cx, (uint8_t)cy };
    return WallMap_HasWall(&s_truth, p, d, WALL_VIEW_KNOWN);
}

// 区画の範囲 [cx0, cx1] × [cy0, cy1] にかかる壁と柱を out に入れる(重なりは気にしない)
static int CollectBoxes(int cx0, int cy0, int cx1, int cy1, Box *out, int max) {
    const double S = WORLD_SECTION_MM, H = WORLD_WALL_HALF;
    int n = 0;
    if (cx0 < 0) cx0 = 0;
    if (cy0 < 0) cy0 = 0;
    if (cx1 > MAZE_SIZE - 1) cx1 = MAZE_SIZE - 1;
    if (cy1 > MAZE_SIZE - 1) cy1 = MAZE_SIZE - 1;
    for (int cy = cy0; cy <= cy1; cy++) {
        for (int cx = cx0; cx <= cx1; cx++) {
            double x = cx * S, y = cy * S;
            if (n + 6 > max) return n;
            // 北・東の壁(南・西は隣の区画の北・東。外周の南・西だけここで足す)
            if (HasWall(cx, cy, DIR_NORTH)) out[n++] = (Box){ x + H, y + S - H, x + S - H, y + S + H };
            if (HasWall(cx, cy, DIR_EAST)) out[n++] = (Box){ x + S - H, y + H, x + S + H, y + S - H };
            if (cy == 0 && HasWall(cx, cy, DIR_SOUTH)) out[n++] = (Box){ x + H, -H, x + S - H, H };
            if (cx == 0 && HasWall(cx, cy, DIR_WEST)) out[n++] = (Box){ -H, y + H, H, y + S - H };
            // 柱(区画の北東の角。南と西の端の柱もここで足す)
            out[n++] = (Box){ x + S - H, y + S - H, x + S + H, y + S + H };
            if (cy == 0) out[n++] = (Box){ x + S - H, -H, x + S + H, H };
            if (cx == 0) out[n++] = (Box){ -H, y + S - H, H, y + S + H };
            if (cx == 0 && cy == 0 && n < max) out[n++] = (Box){ -H, -H, H, H };
        }
    }
    return n;
}

static int CellOf(double v) {
    return (int)floor(v / WORLD_SECTION_MM);
}

// ---- 光線 ----
// 四角との交わり(slab 法)。外から当たる面までの距離と、その面の法線の向き(0: x 面、1: y 面)を返す。
static bool RayBox(double ox, double oy, double dx, double dy, const Box *b, double *t_hit, int *axis) {
    double tmin = -1e30, tmax = 1e30;
    int ax = -1;
    const double o[2] = { ox, oy }, d[2] = { dx, dy };
    const double lo[2] = { b->x0, b->y0 }, hi[2] = { b->x1, b->y1 };
    for (int i = 0; i < 2; i++) {
        if (fabs(d[i]) < 1e-12) {
            if (o[i] < lo[i] || o[i] > hi[i]) return false;
            continue;
        }
        double t1 = (lo[i] - o[i]) / d[i];
        double t2 = (hi[i] - o[i]) / d[i];
        if (t1 > t2) {
            double t = t1;
            t1 = t2;
            t2 = t;
        }
        if (t1 > tmin) {
            tmin = t1;
            ax = i;
        }
        if (t2 < tmax) tmax = t2;
        if (tmin > tmax) return false;
    }
    if (tmin < 0.0 || ax < 0) return false; // 光線の出どころが四角の中(めり込み)は当たりにしない
    *t_hit = tmin;
    *axis = ax;
    return true;
}

bool World_Raycast(double ox, double oy, double dir, double max_mm, double *dist, double *cos_inc) {
    double dx = cos(dir), dy = sin(dir);
    double ex = ox + dx * max_mm, ey = oy + dy * max_mm;
    int cx0 = CellOf(fmin(ox, ex)) - 1, cx1 = CellOf(fmax(ox, ex)) + 1;
    int cy0 = CellOf(fmin(oy, ey)) - 1, cy1 = CellOf(fmax(oy, ey)) + 1;
    static Box boxes[4096];
    int n = CollectBoxes(cx0, cy0, cx1, cy1, boxes, (int)(sizeof(boxes) / sizeof(boxes[0])));
    double best = max_mm;
    int best_axis = -1;
    for (int i = 0; i < n; i++) {
        double t;
        int ax;
        if (RayBox(ox, oy, dx, dy, &boxes[i], &t, &ax) && t < best) {
            best = t;
            best_axis = ax;
        }
    }
    if (best_axis < 0) return false;
    *dist = best;
    *cos_inc = fabs(best_axis == 0 ? dx : dy);
    return true;
}

// ---- 機体の外形 ----
// base_plate.DXF から(docs/plant_sim_design.md 記録 3、1.6)。前の2つの角は 半径15の円弧 → 45°の直線 → 半径15の円弧。
// 円弧は3つの線分で近似する。凸の多角形(反時計回り)。
#define OUTLINE_MAX 32
static double s_outline[OUTLINE_MAX][2];
static int s_outline_n = 0;

static void AddPt(double x, double y) {
    s_outline[s_outline_n][0] = x;
    s_outline[s_outline_n][1] = y;
    s_outline_n++;
}

static void BuildOutline(void) {
    if (s_outline_n > 0) return;
    const double PI = 3.14159265358979;
    const double front = 62.34, back = -37.66, half_w = 35.0, r = 15.0;
    // 右側(y 負)の後ろから、反時計回りに一周する
    AddPt(back, -half_w);
    AddPt(41.99, -half_w);
    // 右前の角: 中心 (41.99, -20.0) の円弧 180°→135°(DXF の角度。機体では y を反転)、直線、中心 (47.34, -14.65) の円弧
    for (int k = 1; k <= 3; k++) {
        double a = (180.0 - 15.0 * k) * PI / 180.0;
        AddPt(41.99 + r * sin(a), -(20.0 + -r * cos(a)));
    }
    for (int k = 0; k <= 3; k++) {
        double a = (135.0 - 15.0 * k) * PI / 180.0;
        AddPt(47.34 + r * sin(a), -(14.65 + -r * cos(a)));
    }
    // 前の辺から左前の角(右前の鏡写し)
    for (int k = 3; k >= 0; k--) {
        double a = (135.0 - 15.0 * k) * PI / 180.0;
        AddPt(47.34 + r * sin(a), 14.65 - r * cos(a));
    }
    for (int k = 3; k >= 1; k--) {
        double a = (180.0 - 15.0 * k) * PI / 180.0;
        AddPt(41.99 + r * sin(a), 20.0 - r * cos(a));
    }
    AddPt(41.99, half_w);
    AddPt(back, half_w);
    (void)front;
}

int World_RobotOutline(const double (**pts)[2]) {
    BuildOutline();
    *pts = (const double (*)[2])s_outline;
    return s_outline_n;
}

// ---- 接触(分離軸の定理で、多角形と四角の重なりと押し戻す向きを求める) ----
static void Project(const double (*p)[2], int n, double ax, double ay, double *mn, double *mx) {
    *mn = 1e30;
    *mx = -1e30;
    for (int i = 0; i < n; i++) {
        double v = p[i][0] * ax + p[i][1] * ay;
        if (v < *mn) *mn = v;
        if (v > *mx) *mx = v;
    }
}

// 重なっていれば true。*px, *py に、多角形を外へ出す最小の移動。
static bool Overlap(const double (*poly)[2], int n, const Box *b, double *px, double *py) {
    double box[4][2] = { { b->x0, b->y0 }, { b->x1, b->y0 }, { b->x1, b->y1 }, { b->x0, b->y1 } };
    double best = 1e30, bx = 0.0, by = 0.0;
    for (int i = 0; i < n + 2; i++) {
        double ax, ay;
        if (i < n) {
            int j = (i + 1) % n;
            ax = poly[j][1] - poly[i][1];
            ay = -(poly[j][0] - poly[i][0]);
            double len = hypot(ax, ay);
            if (len < 1e-9) continue;
            ax /= len;
            ay /= len;
        } else if (i == n) {
            ax = 1.0;
            ay = 0.0;
        } else {
            ax = 0.0;
            ay = 1.0;
        }
        double p0, p1, q0, q1;
        Project(poly, n, ax, ay, &p0, &p1);
        Project((const double (*)[2])box, 4, ax, ay, &q0, &q1);
        if (p1 <= q0 || q1 <= p0) return false;
        // 多角形を + 向きへ出す量と − 向きへ出す量の小さいほう
        double plus = q1 - p0, minus = p1 - q0;
        if (plus < best) {
            best = plus;
            bx = ax;
            by = ay;
        }
        if (minus < best) {
            best = minus;
            bx = -ax;
            by = -ay;
        }
    }
    *px = bx * best;
    *py = by * best;
    return true;
}

// 点が凸の多角形(反時計回り)の中にあるか
static bool InsidePoly(const double (*poly)[2], int n, double x, double y) {
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        double cr = (poly[j][0] - poly[i][0]) * (y - poly[i][1]) - (poly[j][1] - poly[i][1]) * (x - poly[i][0]);
        if (cr < 0.0) return false;
    }
    return true;
}

// 当たった点: 機体の頂点で四角に入っているもの、四角の角で機体に入っているもののうち、押し戻す向き (nx, ny) に一番深いもの。
// どちらもなければ(辺どうし)、機体の頂点のうち押し戻す向きに一番後ろのもの
static void ContactPoint(const double (*poly)[2], int n, const Box *b, double nx, double ny, double *cx, double *cy) {
    double best = -1e30;
    bool found = false;
    double box[4][2] = { { b->x0, b->y0 }, { b->x1, b->y0 }, { b->x1, b->y1 }, { b->x0, b->y1 } };
    double bmax = -1e30, pmin = 1e30;
    for (int i = 0; i < 4; i++) bmax = fmax(bmax, box[i][0] * nx + box[i][1] * ny);
    for (int i = 0; i < n; i++) pmin = fmin(pmin, poly[i][0] * nx + poly[i][1] * ny);
    for (int i = 0; i < n; i++) {
        if (poly[i][0] < b->x0 || poly[i][0] > b->x1 || poly[i][1] < b->y0 || poly[i][1] > b->y1) continue;
        double depth = bmax - (poly[i][0] * nx + poly[i][1] * ny);
        if (depth > best) { best = depth; *cx = poly[i][0]; *cy = poly[i][1]; found = true; }
    }
    for (int i = 0; i < 4; i++) {
        if (!InsidePoly(poly, n, box[i][0], box[i][1])) continue;
        double depth = (box[i][0] * nx + box[i][1] * ny) - pmin;
        if (depth > best) { best = depth; *cx = box[i][0]; *cy = box[i][1]; found = true; }
    }
    if (found) return;
    for (int i = 0; i < n; i++) {
        double v = poly[i][0] * nx + poly[i][1] * ny;
        if (v <= pmin + 1e-9) { *cx = poly[i][0]; *cy = poly[i][1]; return; }
    }
}

// 横・前の面の当たり: 当たった点 (px, py) が壁に食い込む向き(−n)の速さを、機体の回転への力積で止める(記録 22)。
// 並進の速さは車輪で決まるので変えない(押し戻しは位置で行う)。並進の重さを 1 とした力積で考える
static void ContactImpulse(PlantState *s, const PlantParams *p, double px, double py, double nx, double ny) {
    double rx = px - s->x_mm, ry = py - s->y_mm;
    double dir = s->theta_rad - s->beta_rad;
    double w = s->omega_rad_s;
    double vx = s->v_mm_s * cos(dir) - w * ry, vy = s->v_mm_s * sin(dir) + w * rx; // 当たった点の速さ
    double vn = vx * nx + vy * ny;
    if (vn >= 0.0) return; // 離れていく向き
    double rho2 = Plant_YawRadius2(p);
    double rn = rx * ny - ry * nx; // r × n
    double jn = -(1.0 + p->contact_e) * vn / (1.0 + rn * rn / rho2);
    double dw = jn * rn / rho2;
    // 壁に沿ってこする摩擦(当たった点の横すべりを止める向き。法線の力積の μ 倍まで)
    if (p->contact_mu > 0.0f) {
        double tx = -ny, ty = nx;
        double vt = vx * tx + vy * ty;
        double rt = rx * ty - ry * tx; // r × t
        double jt_stop = -vt / (1.0 + rt * rt / rho2);
        double jt_max = p->contact_mu * jn;
        double jt = (jt_stop > jt_max) ? jt_max : ((jt_stop < -jt_max) ? -jt_max : jt_stop);
        dw += jt * rt / rho2;
    }
    Plant_AddYawRate(s, p, dw);
}

ContactKind World_ResolveContact(PlantState *s, const PlantParams *p) {
    BuildOutline();
    ContactKind kind = CONTACT_NONE;
    for (int iter = 0; iter < 4; iter++) {
        double c = cos(s->theta_rad), sn = sin(s->theta_rad);
        double poly[OUTLINE_MAX][2];
        double minx = 1e30, miny = 1e30, maxx = -1e30, maxy = -1e30;
        for (int i = 0; i < s_outline_n; i++) {
            double bx = s_outline[i][0], by = s_outline[i][1];
            poly[i][0] = s->x_mm + c * bx - sn * by;
            poly[i][1] = s->y_mm + sn * bx + c * by;
            minx = fmin(minx, poly[i][0]);
            maxx = fmax(maxx, poly[i][0]);
            miny = fmin(miny, poly[i][1]);
            maxy = fmax(maxy, poly[i][1]);
        }
        static Box boxes[256];
        int n = CollectBoxes(CellOf(minx) - 1, CellOf(miny) - 1, CellOf(maxx) + 1, CellOf(maxy) + 1, boxes, 256);
        bool any = false;
        for (int k = 0; k < n; k++) {
            double px, py;
            if (!Overlap((const double (*)[2])poly, s_outline_n, &boxes[k], &px, &py)) continue;
            any = true;
            // 押し戻す向きが機体の前向き(後ろから押された = 後ろの面が当たった)か
            double push_fwd = (px * c + py * sn) / fmax(hypot(px, py), 1e-9);
            bool rear = push_fwd > 0.7;
            if (rear) {
                if (kind == CONTACT_NONE) kind = CONTACT_REAR;
                // 尻当て: 後ろの面が壁の面にそろう向きへ回す(1回にめり込みの分だけ。近似。記録 10)
                double wall_dir = atan2(py, px);              // 壁から外へ向く法線 = 機体がそろうべき前の向き
                double err = remainder(wall_dir - s->theta_rad, 2.0 * 3.14159265358979);
                double step = hypot(px, py) / 35.0;           // 機体の幅の半分を腕の長さとした角度
                if (err > step) err = step;
                if (err < -step) err = -step;
                s->theta_rad += err;
            } else {
                kind = CONTACT_OTHER;
                if (iter == 0) { // 1ms に1回(押し戻しのくり返しでは足さない)
                    double len = fmax(hypot(px, py), 1e-9), cx = s->x_mm, cy = s->y_mm;
                    ContactPoint((const double (*)[2])poly, s_outline_n, &boxes[k], px / len, py / len, &cx, &cy);
                    ContactImpulse(s, p, cx, cy, px / len, py / len);
                }
            }
            s->x_mm += px;
            s->y_mm += py;
            break; // 動かしたので形を作り直す
        }
        if (!any) break;
    }
    return kind;
}
