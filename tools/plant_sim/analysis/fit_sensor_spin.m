function R = fit_sensor_spin(log_path, step, n_iter)
%FIT_SENSOR_SPIN SEARCH_SPIN のログで壁センサーのモデルを合わせる(docs/plant_sim_design.md 記録 13・14)。
%   R = fit_sensor_spin('M:/.../yuho/logs/search/spin_0001.bin')
%   R = fit_sensor_spin(path, step, n_iter)   step: 何行ごとに使うか(既定 8 = 40ms)、n_iter: 交互に合わせる回数(既定 5)
%
%   モデル(sensor_model.c と同じ): AD = b + k exp(-d/λ) (cos φ)^m
%     d: 受光部から壁・柱の面までの距離[mm]、φ: 面の法線と光線のなす角
%   区画ごとに、置いた位置と向きのずれ (dx, dy, dθ) も一緒に求める(係数と交互に)。
%   光線の幾何は world.c と同じ(区画 180、壁の厚さ 12、柱 12 角、受光部の位置は sensor_model.c)。
%   分かっている壁は回った区画の4辺だけ。光線が分からない壁に先に当たる時刻は使わない。
%
%   必要: tools/matlab(yc.load_log)。Optimization Toolbox は使わない(fminsearch と \ だけ)。
%   結果: R.params(4×4: b, k, λ, m。行は L, FL, FR, R)、R.rms、R.offs(区画ごとの dx, dy[mm], dθ[deg])、
%         R.cells(区画の x, y)。最後に sensor_model.c に貼る行を表示する。

if nargin < 2 || isempty(step), step = 8; end
if nargin < 3 || isempty(n_iter), n_iter = 5; end
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', '..', 'matlab'));   % tools/matlab(+yc)

G = geometry();
L = yc.load_log(log_path);
spins = split_spins(L);
cells = prepare(L, spins, step, G);
fprintf('%d 区画(回り終わったもの)、%d 行ごと\n', numel(cells), step);

offs = zeros(numel(cells), 3);
params = repmat([30 2000 40 1.5], 4, 1);
for it = 1:n_iter
    [params, rms_all] = fit_params(cells, offs, params, G);
    fprintf('iter %d\n', it - 1);
    for i = 1:4
        fprintf('  %-5s b=%6.1f k=%8.1f lam=%6.1f m=%5.2f  RMS %6.1f\n', G.names{i}, params(i, :), rms_all(i));
    end
    for c = 1:numel(cells)
        f = @(v) cell_cost(cells(c), v, params, G);
        offs(c, :) = fminsearch(f, offs(c, :), optimset('TolX', 0.2, 'TolFun', 1, 'MaxIter', 150, 'Display', 'off'));
    end
    fprintf('  offs');
    for c = 1:numel(cells)
        fprintf(' (%d,%d):%+.1f,%+.1f,%+.1f', cells(c).x, cells(c).y, offs(c, :));
    end
    fprintf('\n');
end

R.params = params;
R.rms = rms_all;
R.offs = offs;
R.cells = [[cells.x]' [cells.y]'];
report_ranges(cells, offs, params, G);
fprintf('\n// sensor_model.c に貼る値(b, k, λ, m)\n');
for i = 1:4
    fprintf('//   %-5s %.1f, %.1f, %.1f, %.2f\n', G.names{i}, params(i, :));
end
end

% ---------------------------------------------------------------------------
function G = geometry()
G.S = 180; G.H = 6;
G.names = {'ad_l', 'ad_fl', 'ad_fr', 'ad_r'};
G.SX = [56.16 38.59 38.59 56.16];       % 受光部 x 前
G.SY = [-15.29 30.17 -30.17 15.29];     % 受光部 y 左
G.SA = deg2rad([60 7 -7 -60]);          % 光軸の向き
G.dir_deg = [90 0 -90 180];             % Direction 0 北, 1 東, 2 南, 3 西 → 迷路の座標の向き
G.maxd = 600;
G.ev_spin = 52;                          % app/log_event.h の LOG_EV_SENSOR_SPIN
end

function spins = split_spins(L)
% LOG_EV_SENSOR_SPIN(a:x b:y c:向き d:壁 e:phase)で区画ごとに分ける
idx = find(L.ev == 52);
spins = struct('x', {}, 'y', {}, 'dir', {}, 'walls', {}, 'i0', {}, 'i1', {}, 'i2', {});
for k = idx'
    ph = L.ev_e(k);
    x = L.ev_a(k); y = L.ev_b(k);
    if ph == 0
        spins(end+1) = struct('x', x, 'y', y, 'dir', L.ev_c(k), 'walls', L.ev_d(k), 'i0', k, 'i1', [], 'i2', []); %#ok<AGROW>
    elseif ~isempty(spins) && spins(end).x == x && spins(end).y == y
        if ph == 1, spins(end).i1 = k; else, spins(end).i2 = k; end
    end
end
end

function known = wall_sets(spins)
% 分かっている壁。キー 'x,y,N' / 'x,y,E'(南・西は隣の北・東として)。値は壁あり
known = containers.Map();
for s = spins
    w = s.walls;
    known(sprintf('%d,%d,N', s.x, s.y)) = bitand(w, 1) > 0;
    known(sprintf('%d,%d,E', s.x, s.y)) = bitand(w, 2) > 0;
    known(sprintf('%d,%d,N', s.x, s.y - 1)) = bitand(w, 4) > 0;
    known(sprintf('%d,%d,E', s.x - 1, s.y)) = bitand(w, 8) > 0;
end
end

function [B, K] = boxes(known, cx0, cy0, cx1, cy1, G)
% 壁・柱の四角 B(nb×4: x0 y0 x1 y1)と種類 K(0 壁あり, 1 柱, 2 分からない壁)。外周は壁あり
S = G.S; H = G.H;
B = zeros(0, 4); K = zeros(0, 1);
for cy = cy0:cy1
    for cx = cx0:cx1
        x = cx * S; y = cy * S;
        for side = 'NE'
            key = sprintf('%d,%d,%s', cx, cy, side);
            outer = (side == 'N' && cy == 15) || (side == 'E' && cx == 15);
            if side == 'N', b = [x + H, y + S - H, x + S - H, y + S + H];
            else, b = [x + S - H, y + H, x + S + H, y + S - H]; end
            if outer, kind = 0;
            elseif isKey(known, key), kind = 0; if ~known(key), kind = -1; end
            else, kind = 2; end
            if kind >= 0, B(end+1, :) = b; K(end+1, 1) = kind; end %#ok<AGROW>
        end
        B(end+1, :) = [x + S - H, y + S - H, x + S + H, y + S + H]; K(end+1, 1) = 1; %#ok<AGROW>
    end
end
for cx = max(cx0, 0):cx1   % 外周の南
    B(end+1, :) = [cx * S + H, -H, cx * S + S - H, H]; K(end+1, 1) = 0; %#ok<AGROW>
    B(end+1, :) = [cx * S - H, -H, cx * S + H, H];     K(end+1, 1) = 1; %#ok<AGROW>
end
for cy = max(cy0, 0):cy1   % 外周の西
    B(end+1, :) = [-H, cy * S + H, H, cy * S + S - H]; K(end+1, 1) = 0; %#ok<AGROW>
    B(end+1, :) = [-H, cy * S - H, H, cy * S + H];     K(end+1, 1) = 1; %#ok<AGROW>
end
end

function cells = prepare(L, spins, step, G)
known = wall_sets(spins);
cells = struct('x', {}, 'y', {}, 'B', {}, 'K', {}, 'th', {}, 'ad', {});
ad = [L.ad_l L.ad_fl L.ad_fr L.ad_r];
for s = spins
    if isempty(s.i2), continue; end   % 途中で切れた区画は使わない
    [B, K] = boxes(known, s.x - 3, s.y - 3, s.x + 3, s.y + 3, G);
    idx = (s.i0:step:s.i2 - 1)';
    th = deg2rad(G.dir_deg(s.dir + 1) + (L.angle(idx) - L.angle(s.i0)));
    cells(end+1) = struct('x', s.x, 'y', s.y, 'B', B, 'K', K, 'th', th, 'ad', ad(idx, :)); %#ok<AGROW>
end
end

function [d, cosi, kind] = cast(cell, off, G)
% 全部の時刻・4つのセンサーの距離、角度の cos、当たった物の種類(-1 は何にも当たらない)
th = cell.th + deg2rad(off(3));
px = cell.x * G.S + 90 + off(1);
py = cell.y * G.S + 90 + off(2);
c = cos(th); s = sin(th);
ox = px + c .* G.SX - s .* G.SY;           % n×4
oy = py + s .* G.SX + c .* G.SY;
dx = cos(th + G.SA); dy = sin(th + G.SA);
B = cell.B;
bx0 = reshape(B(:, 1), 1, 1, []); by0 = reshape(B(:, 2), 1, 1, []);
bx1 = reshape(B(:, 3), 1, 1, []); by1 = reshape(B(:, 4), 1, 1, []);
tx1 = (bx0 - ox) ./ dx; tx2 = (bx1 - ox) ./ dx;
ty1 = (by0 - oy) ./ dy; ty2 = (by1 - oy) ./ dy;
txl = min(tx1, tx2); txh = max(tx1, tx2);
tyl = min(ty1, ty2); tyh = max(ty1, ty2);
% 軸に平行な光線(0 で割った): その軸の範囲の中なら制限なし、外なら当たらない
px0 = abs(dx) < 1e-12; py0 = abs(dy) < 1e-12;
inx = (ox >= bx0) & (ox <= bx1); iny = (oy >= by0) & (oy <= by1);
big = 1e30;
txl(px0 & inx) = -big; txh(px0 & inx) = big; txl(px0 & ~inx) = big; txh(px0 & ~inx) = -big;
tyl(py0 & iny) = -big; tyh(py0 & iny) = big; tyl(py0 & ~iny) = big; tyh(py0 & ~iny) = -big;
tmin = max(txl, tyl); tmax = min(txh, tyh);
t = tmin; t(~(tmin <= tmax & tmin >= 0)) = Inf;
[d, j] = min(t, [], 3);
xf = txl >= tyl;
n = size(d, 1);
lin = (1:n)' + (0:3) * n + (j - 1) * n * 4;
xface = xf(lin);
cosi = abs(dy); cosi(xface) = abs(dx(xface));
kind = cell.K(j);
hit = isfinite(d) & d < G.maxd;
kind(~hit) = -1;
d(~hit) = G.maxd;
end

function v = model(p, d, c, hit)
v = p(1) + hit .* p(2) .* exp(-d ./ p(3)) .* max(c, 1e-3) .^ p(4);
end

function [b, k] = linear_bk(d, c, hit, y, lam, m)
% λ と m を決めると b と k は一次なので、最小二乗で直接解く
g = hit .* exp(-d ./ lam) .* max(c, 1e-3) .^ m;
x = [ones(size(g)) g] \ y;
b = x(1); k = x(2);
end

function [params, rms_all] = fit_params(cells, offs, params, G)
D = []; C = []; KD = []; Y = [];
for c = 1:numel(cells)
    [d, ci, kd] = cast(cells(c), offs(c, :), G);
    D = [D; d]; C = [C; ci]; KD = [KD; kd]; Y = [Y; cells(c).ad]; %#ok<AGROW>
end
rms_all = zeros(1, 4);
for i = 1:4
    use = KD(:, i) ~= 2;
    d = D(use, i); c = C(use, i); y = Y(use, i); hit = KD(use, i) >= 0;
    % λ と m だけを fminsearch で探す(λ は log で、m は 0〜8 に抑える)
    f = @(u) sse_lm(u, d, c, hit, y);
    u = fminsearch(f, [log(params(i, 3)) params(i, 4)], optimset('TolX', 1e-4, 'TolFun', 1e-2, 'Display', 'off'));
    lam = exp(u(1)); m = min(max(u(2), 0), 8);
    [b, k] = linear_bk(d, c, hit, y, lam, m);
    params(i, :) = [b k lam m];
    rms_all(i) = sqrt(mean((model(params(i, :), d, c, hit) - y) .^ 2));
end
end

function e = sse_lm(u, d, c, hit, y)
lam = exp(u(1)); m = min(max(u(2), 0), 8);
[b, k] = linear_bk(d, c, hit, y, lam, m);
e = sum((b + hit .* k .* exp(-d ./ lam) .* max(c, 1e-3) .^ m - y) .^ 2);
end

function e = cell_cost(cell, off, params, G)
[d, c, kd] = cast(cell, off, G);
e = 0;
for i = 1:4
    use = kd(:, i) ~= 2;
    e = e + sum((model(params(i, :), d(use, i), c(use, i), kd(use, i) >= 0) - cell.ad(use, i)) .^ 2);
end
end

function report_ranges(cells, offs, params, G)
% 使う所に絞った誤差(記録 13 の表と同じ範囲)
D = []; C = []; KD = []; Y = [];
for c = 1:numel(cells)
    [d, ci, kd] = cast(cells(c), offs(c, :), G);
    D = [D; d]; C = [C; ci]; KD = [KD; kd]; Y = [Y; cells(c).ad]; %#ok<AGROW>
end
fprintf('\n使う所に絞った誤差\n');
for i = 1:4
    use = KD(:, i) ~= 2; hit = KD(:, i) >= 0;
    p = model(params(i, :), D(:, i), C(:, i), hit); r = p - Y(:, i);
    sel = {D(:, i) >= 100 & D(:, i) < 130 & C(:, i) >= 0.8 & C(:, i) < 0.95, 'd 100-130 cos .8-.95';
           D(:, i) < 80, 'd < 80';
           D(:, i) >= 80 & D(:, i) < 250, 'd 80-250';
           D(:, i) >= 250 | ~hit, 'no hit / d>=250'};
    for k = 1:size(sel, 1)
        m = use & sel{k, 1};
        if nnz(m) > 30
            fprintf('  %-5s %-22s N %5d meas %6.1f pred %6.1f rms %5.1f\n', G.names{i}, sel{k, 2}, nnz(m), ...
                    mean(Y(m, i)), mean(p(m)), sqrt(mean(r(m) .^ 2)));
        end
    end
end
end
