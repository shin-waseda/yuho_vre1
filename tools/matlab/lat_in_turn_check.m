function R = lat_in_turn_check(files)
%LAT_IN_TURN_CHECK 曲線の最中の横のずれの FB(最短走行の LAT IN TURN)の効きを検証する。
%   R = lat_in_turn_check()        % 2026-12-11 の FAST_TEST のログ(OFF 3 本 / ON 2 本)
%   R = lat_in_turn_check({'logs/search/fast_0131.csv', 'logs/search/fast_0132.csv'})
%
% 旋回を1つずつ切り出し(SLALOM → MOTION_DONE motion=2)、**同じ番号の旋回どうしで** OFF と ON を比べる
% (対応のある比較)。走りごとの平均だけだと、経路のどの旋回で効いたのかが分からず、
% 1本ごとの置き方のばらつきと区別できない。
% ON / OFF は LOG_EV_FAST_LARGE の corr の 0x40(CORR_LAT_TURN)で見分ける。
%
% 見るもの:
%   - 旋回ごとの |lat_err| の平均・最大(曲線の最中だけ)と、旋回を出た所の lat_err
%   - 旋回ごとの |lat_ofs| の平均(OFF ならほぼ 0 になるはず = 仕掛けが切れている確かめ)
%   - 飽和の確かめ: LATERAL_OFS_MAX_DEG(3°)への張り付き、LATERAL_OFS_RATE_DPS(30dps)への張り付き
%   - 設計どおりの比: Δθ = −lat_err / LATERAL_L_MM [rad] になっているか(傾きが 1 なら設計どおり)

CLAMP_DEG = 3.0;    % params.h の LATERAL_OFS_MAX_DEG
RATE_DPS  = 30.0;   % params.h の LATERAL_OFS_RATE_DPS
L_MM      = 100.0;  % params.h の LATERAL_L_MM
DT        = 0.005;  % ログの間引き後の刻み(SEARCH_LOG_DECIMATION 5 → 200行/s)

if nargin < 1 || isempty(files)
    base = fullfile(yc.root(), 'logs', 'search');
    names = {'fast_0129.csv', 'fast_0131.csv', 'fast_0133.csv', 'fast_0132.csv', 'fast_0134.csv'};
    files = cellfun(@(n) fullfile(base, n), names, 'UniformOutput', false);
end

runs = struct('name', {}, 'on', {}, 'nturn', {}, 'dir', {}, ...
              'lat_mean', {}, 'lat_max', {}, 'lat_exit', {}, 'ofs_mean', {}, 'ofs_max', {}, ...
              'rate_hit', {}, 'clamp_hit', {}, 'along_max', {}, 'g_mean', {}, 'g_max', {}, ...
              'tend', {}, 'dist', {}, 'vbat_min', {});

for k = 1:numel(files)
    L = yc.load_log(files{k});
    [~, nm] = fileparts(files{k});

    % ---- ON / OFF(corr の 0x40)----
    on = false;
    [~, ~, txt] = yc.find_events(L, 'FAST_LARGE');
    if ~isempty(txt)
        v = yc.event_values(txt(1));
        if isfield(v, 'corr'), on = bitand(uint16(v.corr), uint16(64)) ~= 0; end
    end

    % ---- 旋回の区間(SLALOM の行 → 次の MOTION_DONE motion=2 の行)----
    [is, ~, ~] = yc.find_events(L, 'SLALOM');
    [im, ~, mtxt] = yc.find_events(L, 'MOTION_DONE');
    done2 = false(numel(im), 1);
    for j = 1:numel(im)
        v = yc.event_values(mtxt(j));
        done2(j) = isfield(v, 'motion') && v.motion == 2;
    end
    im = im(done2);

    [it, ~, ttxt] = yc.find_events(L, 'TURN_KIND');
    nt = numel(is);
    dirs = nan(nt, 1);
    for j = 1:min(nt, numel(it))
        v = yc.event_values(ttxt(j));
        if isfield(v, 'right'), dirs(j) = v.right; end
    end

    lat_mean = nan(nt,1); lat_max = nan(nt,1); lat_exit = nan(nt,1);
    ofs_mean = nan(nt,1); ofs_max = nan(nt,1); rate_hit = nan(nt,1); clamp_hit = nan(nt,1);
    gall = [];   % 旋回の最中の横 G(v × ω / g)。1 を超えていたらモデルの外で、滑って比較にならない
    for j = 1:nt
        e = im(find(im > is(j), 1));           % その旋回の終わり
        if isempty(e), nt = j - 1; break, end
        s = is(j):e;
        le = abs(L.lat_err(s));
        lo = abs(L.lat_ofs(s));
        lat_mean(j) = mean(le);
        lat_max(j)  = max(le);
        lat_exit(j) = L.lat_err(e);            % 符号つき(出た所のずれ)
        ofs_mean(j) = mean(lo);
        ofs_max(j)  = max(lo);
        clamp_hit(j) = mean(lo > CLAMP_DEG * 0.98);
        d = abs(diff(L.lat_ofs(s))) / DT;      % Δθ を変えた速さ[dps]
        rate_hit(j) = mean(d > RATE_DPS * 0.95);
        v = 0.5 * (L.vl(s) + L.vr(s));
        gall = [gall; abs(v .* (L.gyro_z(s) * pi / 180)) / 9810]; %#ok<AGROW>
    end

    r = struct();
    r.name = nm; r.on = on; r.nturn = nt; r.dir = dirs(1:nt);
    r.lat_mean = lat_mean(1:nt); r.lat_max = lat_max(1:nt); r.lat_exit = lat_exit(1:nt);
    r.ofs_mean = ofs_mean(1:nt); r.ofs_max = ofs_max(1:nt);
    r.rate_hit = rate_hit(1:nt); r.clamp_hit = clamp_hit(1:nt);
    r.along_max = max(abs(L.along_err));
    r.g_mean = mean(gall); r.g_max = max(gall);
    r.tend = L.time_s(end);
    r.dist = max(L.dist);
    vb = L.vbat(L.vbat > 0);
    r.vbat_min = min(vb);
    runs(end+1) = r; %#ok<AGROW>
end

% ---- 1本ごとのまとめ ----
fprintf('\n== 走りごと ==\n');
fprintf('%-12s %-4s %6s %8s %8s %8s %8s %8s %6s %6s %7s %7s\n', ...
        'log', 'LAT', 'turns', '|lat|avg', '|lat|max', '|ofs|avg', '|ofs|max', 'along', 'Gavg', 'Gmax', 't[s]', 'vbat');
for k = 1:numel(runs)
    r = runs(k);
    fprintf('%-12s %-4s %6d %8.3f %8.3f %8.3f %8.3f %8.2f %6.2f %6.2f %7.2f %7.2f\n', r.name, ...
            ternary(r.on, 'ON', 'OFF'), r.nturn, mean(r.lat_mean), max(r.lat_max), ...
            mean(r.ofs_mean), max(r.ofs_max), r.along_max, r.g_mean, r.g_max, r.tend, r.vbat_min);
end
if any([runs.g_max] > 1.0)
    fprintf('** 旋回中の横 G が 1 を超えた走りがある。モデルの外なので、滑りで比較が壊れることがある **\n');
end

% ---- 対応づけができるか(旋回の数と向きが同じでないと比べられない)----
nt = min([runs.nturn]);
ok = true;
for k = 2:numel(runs)
    if ~isequal(runs(k).dir(1:nt), runs(1).dir(1:nt)), ok = false; end
end
fprintf('\n旋回の数 %d(そろえた)、向きの並びは %s\n', nt, ternary(ok, '全部同じ(対応づけできる)', '違う(対応づけできない)'));
if ~ok
    warning('旋回の向きの並びが違うので、旋回ごとの比較はできません');
end

offi = find(~[runs.on]); oni = find([runs.on]);
A = cell2mat(arrayfun(@(r) r.lat_mean(1:nt), runs(offi), 'UniformOutput', false));  % nt x nOFF
B = cell2mat(arrayfun(@(r) r.lat_mean(1:nt), runs(oni),  'UniformOutput', false));  % nt x nON
Ao = cell2mat(arrayfun(@(r) r.ofs_mean(1:nt), runs(offi), 'UniformOutput', false));
Bo = cell2mat(arrayfun(@(r) r.ofs_mean(1:nt), runs(oni),  'UniformOutput', false));
Ax = cell2mat(arrayfun(@(r) abs(r.lat_exit(1:nt)), runs(offi), 'UniformOutput', false));
Bx = cell2mat(arrayfun(@(r) abs(r.lat_exit(1:nt)), runs(oni),  'UniformOutput', false));

mA = mean(A, 2); mB = mean(B, 2);
d = mB - mA;                                   % 旋回ごとの差(− なら ON で小さい)
better = sum(d < 0);
p = sign_test_p(better, nt);

fprintf('\n== 旋回ごと(OFF %d 本の平均 vs ON %d 本の平均)==\n', numel(offi), numel(oni));
fprintf('%5s %4s %10s %10s %9s | %9s %9s | %9s %9s\n', ...
        'turn', 'dir', 'OFF|lat|', 'ON|lat|', 'diff', 'OFF|ofs|', 'ON|ofs|', 'OFF exit', 'ON exit');
for j = 1:nt
    fprintf('%5d %4d %10.3f %10.3f %9.3f | %9.3f %9.3f | %9.3f %9.3f\n', ...
            j, runs(1).dir(j), mA(j), mB(j), d(j), mean(Ao(j,:)), mean(Bo(j,:)), ...
            mean(Ax(j,:)), mean(Bx(j,:)));
end

fprintf('\n曲線の最中の |lat_err| 平均: OFF %.3f mm → ON %.3f mm (%.1f%%)\n', ...
        mean(mA), mean(mB), 100 * (mean(mB) / mean(mA) - 1));
fprintf('旋回を出た所の |lat_err| 平均: OFF %.3f mm → ON %.3f mm (%.1f%%)\n', ...
        mean(Ax(:)), mean(Bx(:)), 100 * (mean(Bx(:)) / mean(Ax(:)) - 1));
fprintf('ON で小さくなった旋回: %d / %d (符号検定 p = %.4f)\n', better, nt, p);
fprintf('旋回ごとの差: 平均 %+.3f mm, 標準偏差 %.3f mm\n', mean(d), std(d));

% 1本ごとのばらつき(同じ条件の中の広がり)と、条件の差を比べる
if numel(offi) >= 2
    spread = mean(std(A, 0, 2));
    fprintf('同じ OFF の中の旋回ごとのばらつき(標準偏差の平均) %.3f mm ← 条件の差 %.3f mm と比べる\n', ...
            spread, abs(mean(d)));
end

% ---- 仕掛けが切れている / 入っている確かめ ----
fprintf('\n== 仕掛けの確かめ ==\n');
fprintf('曲線の最中の |lat_ofs| 平均: OFF %.3f deg (0 に近いほど「切れている」), ON %.3f deg\n', ...
        mean(Ao(:)), mean(Bo(:)));
fprintf('クランプ(%.1f deg)に張り付いた割合: OFF %.3f%%, ON %.3f%%\n', CLAMP_DEG, ...
        100 * mean(cell2mat(arrayfun(@(r) r.clamp_hit(1:nt), runs(offi), 'UniformOutput', false)), 'all'), ...
        100 * mean(cell2mat(arrayfun(@(r) r.clamp_hit(1:nt), runs(oni),  'UniformOutput', false)), 'all'));
fprintf('レート制限(%.0f dps)に張り付いた割合: OFF %.2f%%, ON %.2f%%\n', RATE_DPS, ...
        100 * mean(cell2mat(arrayfun(@(r) r.rate_hit(1:nt), runs(offi), 'UniformOutput', false)), 'all'), ...
        100 * mean(cell2mat(arrayfun(@(r) r.rate_hit(1:nt), runs(oni),  'UniformOutput', false)), 'all'));

% ---- 設計どおりの比か(Δθ = −e/L)。ON の旋回の最中の点で傾きを見る ----
x = []; y = [];
for k = oni
    L = yc.load_log(files{k});
    [is, ~, ~] = yc.find_events(L, 'SLALOM');
    [im, ~, mtxt] = yc.find_events(L, 'MOTION_DONE');
    keep = false(numel(im), 1);
    for j = 1:numel(im)
        v = yc.event_values(mtxt(j));
        keep(j) = isfield(v, 'motion') && v.motion == 2;
    end
    im = im(keep);
    for j = 1:numel(is)
        e = im(find(im > is(j), 1));
        if isempty(e), break, end
        s = is(j):e;
        x = [x; -L.lat_err(s) / L_MM * 180 / pi]; %#ok<AGROW>  設計の Δθ[deg]
        y = [y; L.lat_ofs(s)];                    %#ok<AGROW>  実際の Δθ[deg]
    end
end
c = polyfit(x, y, 1);
rr = corr_coef(x, y);
fprintf('設計の Δθ に対する実際の Δθ: 傾き %.3f(1 なら設計どおり), 切片 %+.3f deg, 相関 %.3f\n', c(1), c(2), rr);

R = struct('runs', runs, 'nturn', nt, 'off_lat', mA, 'on_lat', mB, 'diff', d, ...
           'better', better, 'p_sign', p, 'slope', c(1), 'corr', rr);

% ---- 図 ----
f = figure('Visible', 'off', 'Position', [100 100 1100 420]);
subplot(1, 2, 1);
bar([mA mB]);
grid on; xlabel('旋回の番号'); ylabel('曲線の最中の |lat_err| の平均 [mm]');
legend({'LAT IN TURN OFF', 'ON'}, 'Location', 'best');
title(sprintf('旋回ごと(OFF %d 本 / ON %d 本の平均)', numel(offi), numel(oni)));
subplot(1, 2, 2);
plot(x, y, '.', 'MarkerSize', 4); hold on;
xl = [min(x) max(x)];
plot(xl, polyval(c, xl), 'r-', 'LineWidth', 1.2);
plot(xl, xl, 'k--');
grid on; xlabel('設計の \Delta\theta = -e / L [deg]'); ylabel('実際の lat_ofs [deg]');
legend({'ON の旋回の最中', sprintf('合わせた線(傾き %.2f)', c(1)), '傾き 1'}, 'Location', 'best');
title('設計どおりに出ているか');
out = fullfile(yc.root(), 'logs', 'search', 'lat_in_turn_check.png');
exportgraphics(f, out, 'Resolution', 150);
close(f);
fprintf('\n図: %s\n', out);
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end

function p = sign_test_p(k, n)
%SIGN_TEST_P 両側の符号検定(p = 1/2)。Statistics Toolbox を使わない。
k = min(k, n - k);
p = 0;
for i = 0:k
    p = p + nchoosek(n, i) * 0.5^n;
end
p = min(1, 2 * p);
end

function r = corr_coef(x, y)
x = x - mean(x); y = y - mean(y);
r = sum(x .* y) / sqrt(sum(x.^2) * sum(y.^2));
end
