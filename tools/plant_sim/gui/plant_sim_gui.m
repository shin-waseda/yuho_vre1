function app = plant_sim_gui()
%PLANT_SIM_GUI plant_sim の GUI(docs/plant_sim_design.md 記録 16)。
%   app = plant_sim_gui()
%
%   - 迷路: 開く(maze_sim と同じ classic 形式)、外周だけの迷路を作る、クリックで壁を置く・消す、保存する
%   - 走らせる: メニューとモードを選ぶ(ファームウェアの mode_ui.c から読む)。その先で聞かれる値は、
%     plant_sim の下見(--probe)でファームウェアに聞いて一覧を出す(記録 17)。選ぶたびに操作の手順(--ops)を足し、
%     手かざしの待ちまで来たら走らせられる
%   - 再生: 本当の位置の機体の形・センサーの光線・通った跡を、時間を動かして見る
%
%   コンパイルするファームウェアは tools/plant_sim/fw_root.local(build.sh と同じ)。
%   ビルドは「ビルド」で Git Bash の sh を使って build.sh を呼ぶ。

here = fileparts(mfilename('fullpath'));
P.sim_dir = fullfile(here, '..');
P.exe = fullfile(P.sim_dir, 'build', 'plant_sim.exe');
P.run_dir = fullfile(P.sim_dir, 'build', 'gui_run');
P.fw = fw_root(P.sim_dir);

S = struct();                    % 状態
S.maze = maze_empty();
S.maze_path = '';
S.menus = read_menus(P.fw);
S.choices = struct('name', {}, 'label', {}, 'sel', {});   % 選んだ値(名前、表示、sel の段数)
S.probe = struct('kind', 'none');                          % 下見の結果
S.geo = read_geometry(P.exe);
S.T = [];                        % 再生する本当の状態(table)
S.k = 1;
S.timer = [];

% ---- 画面 ----
fig = uifigure('Name', 'plant_sim', 'Position', [60 60 1400 860]);
g = uigridlayout(fig, [2 2]);
g.ColumnWidth = {380, '1x'};
g.RowHeight = {'1x', 90};

left = uigridlayout(g, [3 1]);
left.Layout.Row = [1 2]; left.Layout.Column = 1;
left.RowHeight = {130, '1x', 130};

% 迷路
pm = uipanel(left, 'Title', '迷路');
gm = uigridlayout(pm, [3 3]); gm.RowHeight = {28, 28, 28};
uibutton(gm, 'Text', '開く', 'ButtonPushedFcn', @(~, ~) on_open_maze());
uibutton(gm, 'Text', '外周だけ', 'ButtonPushedFcn', @(~, ~) on_new_maze());
uibutton(gm, 'Text', '保存', 'ButtonPushedFcn', @(~, ~) on_save_maze());
cb_edit = uicheckbox(gm, 'Text', 'クリックで壁を置く・消す', 'Value', false);
cb_edit.Layout.Column = [1 3];
lbl_maze = uilabel(gm, 'Text', '(外周だけ)');
lbl_maze.Layout.Column = [1 3];

% 走らせる
pr = uipanel(left, 'Title', '走らせる');
gr = uigridlayout(pr, [11 2]);
gr.RowHeight = repmat({26}, 1, 11); gr.RowHeight{3} = 110; gr.RowHeight{9} = 34;
gr.RowSpacing = 6; gr.Scrollable = 'on';
gr.ColumnWidth = {110, '1x'};
uilabel(gr, 'Text', 'メニュー');
dd_menu = uidropdown(gr, 'Items', {S.menus.name}, 'ValueChangedFcn', @(~, ~) on_menu());
uilabel(gr, 'Text', 'モード');
dd_mode = uidropdown(gr, 'Items', {''}, 'ValueChangedFcn', @(~, ~) restart_choices());
tb_choices = uitable(gr, 'ColumnName', {'選んだ値', ''}, 'ColumnWidth', {'1x', 90}, 'RowName', {});
tb_choices.Layout.Column = [1 2];
lbl_next = uilabel(gr, 'Text', '次の値');
dd_next = uidropdown(gr, 'Items', {''});
gn = uigridlayout(gr, [1 3]); gn.Layout.Column = [1 2]; gn.Padding = [0 0 0 0];
bt_decide = uibutton(gn, 'Text', '決める', 'ButtonPushedFcn', @(~, ~) on_decide());
uibutton(gn, 'Text', '1つ戻す', 'ButtonPushedFcn', @(~, ~) on_back());
uibutton(gn, 'Text', '最初から', 'ButtonPushedFcn', @(~, ~) restart_choices());
uilabel(gr, 'Text', '時間の上限[s]');
ef_limit = uieditfield(gr, 'numeric', 'Value', 1200, 'Limits', [1 7200]);
uilabel(gr, 'Text', '雑音の種');
ef_seed = uieditfield(gr, 'numeric', 'Value', 1, 'Limits', [0 Inf], 'RoundFractionalValues', 'on');
uilabel(gr, 'Text', '操作の手順');
ef_ops = uieditfield(gr, 'text');
lbl_ops = uilabel(gr, 'Text', ['sel N: 車輪を N 段回してボタン / click / hand / wait ms', newline, ...
                               '値を選ぶと自動で足す。手で書き換えてもよい']);
lbl_ops.Layout.Column = [1 2]; lbl_ops.WordWrap = 'on';
cb_sd = uicheckbox(gr, 'Text', '実機と同じログ(.bin)も書く', 'Value', true);
cb_sd.Layout.Column = [1 2];
gb = uigridlayout(gr, [1 2]); gb.Layout.Column = [1 2]; gb.Padding = [0 0 0 0];
uibutton(gb, 'Text', 'ビルド', 'ButtonPushedFcn', @(~, ~) on_build());
uibutton(gb, 'Text', '走らせる', 'ButtonPushedFcn', @(~, ~) on_run(), 'FontWeight', 'bold');

% 結果
po = uipanel(left, 'Title', '結果');
go = uigridlayout(po, [1 1]);
ta_out = uitextarea(go, 'Editable', 'off', 'FontName', 'Consolas', 'FontSize', 10);

% 迷路の図
ax = uiaxes(g);
ax.Layout.Row = 1; ax.Layout.Column = 2;
axis(ax, 'equal'); hold(ax, 'on'); box(ax, 'on');
ax.XLim = [-20 16 * 180 + 20]; ax.YLim = [-20 16 * 180 + 20];
ax.XTick = 0:180:2880; ax.YTick = 0:180:2880;
ax.XTickLabel = string(0:16); ax.YTickLabel = string(0:16);
ax.XGrid = 'on'; ax.YGrid = 'on'; ax.GridAlpha = 0.08;
xlabel(ax, '区画 x(東)'); ylabel(ax, '区画 y(北)');
h.walls = plot(ax, NaN, NaN, '-', 'Color', [0.15 0.15 0.15], 'LineWidth', 2.5);
h.pillars = plot(ax, NaN, NaN, 's', 'MarkerSize', 3, 'MarkerFaceColor', [0.3 0.3 0.3], 'Color', [0.3 0.3 0.3]);
h.trail = plot(ax, NaN, NaN, '-', 'Color', [0.2 0.45 0.85], 'LineWidth', 1);
h.rays = plot(ax, NaN, NaN, '-', 'Color', [0.9 0.35 0.1], 'LineWidth', 1);
h.robot = patch(ax, NaN, NaN, [0.2 0.6 0.3], 'FaceAlpha', 0.5, 'EdgeColor', [0.1 0.35 0.15]);
h.crash = plot(ax, NaN, NaN, 'rx', 'MarkerSize', 12, 'LineWidth', 2);
ax.ButtonDownFcn = @(~, e) on_click(e);
h.walls.HitTest = 'off'; h.pillars.HitTest = 'off'; h.trail.HitTest = 'off';
h.rays.HitTest = 'off'; h.robot.HitTest = 'off'; h.crash.HitTest = 'off';

% 再生
pp = uipanel(g, 'Title', '再生');
pp.Layout.Row = 2; pp.Layout.Column = 2;
gp = uigridlayout(pp, [1 5]);
gp.ColumnWidth = {70, '1x', 90, 120, 360};
bt_play = uibutton(gp, 'Text', '▶', 'ButtonPushedFcn', @(~, ~) on_play());
sl = uislider(gp, 'Limits', [0 1], 'Value', 0, 'ValueChangingFcn', @(~, e) on_slide(e.Value), ...
              'ValueChangedFcn', @(s, ~) on_slide(s.Value));
dd_rate = uidropdown(gp, 'Items', {'×1', '×2', '×5', '×10', '×30'}, 'Value', '×5');
lbl_t = uilabel(gp, 'Text', 't = - s');
lbl_ad = uilabel(gp, 'Text', '', 'FontName', 'Consolas');

fig.CloseRequestFcn = @(~, ~) on_close();
draw_maze();
on_menu();

app.fig = fig;
app.open_maze = @load_maze_file;
app.set_ops = @(s) set(ef_ops, 'Value', s);
app.run = @on_run;
app.seek = @(t) seek_time(t);
app.select = @select_mode;
app.choose = @choose_value;   % 次の値を表示の文字で選んで決める(試す用)

% =====================================================================
    function on_menu()
        m = S.menus(strcmp({S.menus.name}, dd_menu.Value));
        dd_mode.Items = m.modes;
        dd_mode.Value = m.modes{1};
        dd_mode.Enable = matlab.lang.OnOffSwitchState(numel(m.modes) > 1);
        restart_choices();
    end

    function select_mode(menu_name, mode_name)
        dd_menu.Value = menu_name;
        on_menu();
        dd_mode.Value = mode_name;
        restart_choices();
    end

    % メニューとモードを選ぶ分の手順
    function ops = base_ops()
        im = find(strcmp({S.menus.name}, dd_menu.Value)) - 1;
        m = S.menus(im + 1);
        ops = sprintf('sel %d', im);
        if numel(m.modes) > 1
            ops = sprintf('%s; sel %d', ops, find(strcmp(m.modes, dd_mode.Value)) - 1);
        end
    end

    function ops = choice_ops()
        ops = base_ops();
        for c = S.choices
            ops = sprintf('%s; sel %d', ops, c.sel);
        end
    end

    function restart_choices()
        S.choices = S.choices([]);
        do_probe();
    end

    function on_back()
        if isempty(S.choices), return; end
        S.choices(end) = [];
        do_probe();
    end

    function on_decide()
        if ~strcmp(S.probe.kind, 'value'), return; end
        i = find(strcmp(dd_next.Items, dd_next.Value)) - 1;          % 0 から数えた番号
        n = mod(i - S.probe.start, S.probe.count);                   % 始めの番号から回す段数
        S.choices(end + 1) = struct('name', S.probe.name, 'label', dd_next.Value, 'sel', n);
        do_probe();
    end

    function choose_value(label)
        dd_next.Value = label;
        on_decide();
    end

    % 下見: 今の手順の先で、ファームウェアが何を待つかを聞く(plant_sim run --probe)
    function do_probe()
        tb_choices.Data = [{S.choices.name}' {S.choices.label}'];
        ops = choice_ops();
        if ~isfile(P.exe)
            S.probe = struct('kind', 'none');
            lbl_next.Text = '(ビルドが要る)';
            dd_next.Items = {''}; dd_next.Enable = 'off'; bt_decide.Enable = 'off';
            ef_ops.Value = ops;
            return;
        end
        if ~isfolder(P.run_dir), mkdir(P.run_dir); end
        fw_file = fullfile(P.run_dir, 'probe_stdout.txt');
        % フラッシュも渡す(最短走行は、探索で残した地図があるかで次に聞くことが変わる)
        [~, out] = system(sprintf('"%s" run --probe --ops "%s" --limit-ms 60000 --flash "%s" 2>&1 1>"%s"', ...
                                  P.exe, ops, fullfile(P.run_dir, 'flash.bin'), fw_file));
        fw_lines = strtrim(splitlines(string(fileread(fw_file))));
        fw_lines = fw_lines(fw_lines ~= "");
        L = splitlines(string(out));
        line = L(startsWith(L, "probe" + char(9)));
        S.probe = struct('kind', 'none');
        if ~isempty(line)
            f = split(line(end), char(9));
            S.probe.kind = char(f(2));
            if S.probe.kind == "value"
                S.probe.name = char(f(3)); S.probe.unit = char(f(4));
                S.probe.start = str2double(f(5)); S.probe.count = str2double(f(6));
                S.probe.values = str2double(split(f(7), ','))';
            end
        end
        switch S.probe.kind
            case 'value'
                lbl_next.Text = S.probe.name;
                dd_next.Items = arrayfun(@(v) strtrim(sprintf('%g %s', v, S.probe.unit)), S.probe.values, ...
                                         'UniformOutput', false);
                dd_next.Value = dd_next.Items{S.probe.start + 1};
                dd_next.Enable = 'on'; bt_decide.Enable = 'on';
                ef_ops.Value = ops;
            case 'hand'
                lbl_next.Text = '準備ができた';
                dd_next.Items = {'手かざしで走り出す'}; dd_next.Enable = 'off'; bt_decide.Enable = 'off';
                ef_ops.Value = [ops '; hand'];
            otherwise
                % 値でも手かざしでもない待ち(地図がない、など)。ファームウェアの最後の表示で理由を出す
                lbl_next.Text = '(値でない待ち)';
                msg = '手順を手で足す';
                if ~isempty(fw_lines), msg = char(fw_lines(end)); end
                dd_next.Items = {msg}; dd_next.Enable = 'off'; bt_decide.Enable = 'off';
                dd_next.Tooltip = msg;
                ef_ops.Value = ops;
        end
    end

    % ---- 迷路 ----
    function on_open_maze()
        [f, d] = uigetfile({'*.txt', '迷路(classic)'}, '迷路を開く', fullfile(P.sim_dir, '..', 'maze_sim'));
        if isequal(f, 0), return; end
        load_maze_file(fullfile(d, f));
    end

    function load_maze_file(path)
        S.maze = maze_read(path);
        S.maze_path = path;
        lbl_maze.Text = path;
        draw_maze();
    end

    function on_new_maze()
        S.maze = maze_empty();
        S.maze_path = '';
        lbl_maze.Text = '(外周だけ)';
        draw_maze();
    end

    function on_save_maze()
        [f, d] = uiputfile({'*.txt', '迷路(classic)'}, '迷路を保存', 'maze.txt');
        if isequal(f, 0), return; end
        maze_write(S.maze, fullfile(d, f));
        S.maze_path = fullfile(d, f);
        lbl_maze.Text = S.maze_path;
    end

    function on_click(e)
        if ~cb_edit.Value, return; end
        p = e.IntersectionPoint(1:2) / 180;     % 区画の単位
        % 一番近い境界の線(縦か横)を選ぶ
        fx = p(1) - round(p(1)); fy = p(2) - round(p(2));
        if abs(fx) < abs(fy)             % 縦の線(東西の壁): x = round(p1) の線、区画の行 floor(p2)
            bx = round(p(1)); cy = floor(p(2));
            if bx <= 0 || bx >= 16 || cy < 0 || cy > 15, return; end
            S.maze.east(cy + 1, bx) = ~S.maze.east(cy + 1, bx);
        else                             % 横の線(南北の壁)
            by = round(p(2)); cx = floor(p(1));
            if by <= 0 || by >= 16 || cx < 0 || cx > 15, return; end
            S.maze.north(by, cx + 1) = ~S.maze.north(by, cx + 1);
        end
        S.maze_path = '';
        lbl_maze.Text = '(編集した迷路。走らせるときは一時ファイルに書く)';
        draw_maze();
    end

    function draw_maze()
        [x, y] = maze_lines(S.maze);
        h.walls.XData = x; h.walls.YData = y;
        [px, py] = meshgrid(0:16, 0:16);
        h.pillars.XData = px(:) * 180; h.pillars.YData = py(:) * 180;
    end

    % ---- ビルドと走らせる ----
    function on_build()
        sh = find_sh();
        ta_out.Value = {'ビルドしています…'}; drawnow;
        [st, out] = system(sprintf('"%s" "%s"', sh, fullfile(P.sim_dir, 'build.sh')));
        ta_out.Value = splitlines(string(out));
        if st ~= 0, uialert(fig, 'ビルドに失敗しました(結果の欄を見てください)', 'ビルド'); end
        S.geo = read_geometry(P.exe);
        S.menus = read_menus(P.fw);    % ファームウェアのメニューが変わっているかもしれない
        dd_menu.Items = {S.menus.name};
        on_menu();
    end

    function on_run()
        if ~isfile(P.exe)
            uialert(fig, 'plant_sim がまだビルドされていません。「ビルド」を押してください', '走らせる');
            return;
        end
        stop_play();
        if ~isfolder(P.run_dir), mkdir(P.run_dir); end
        maze_file = fullfile(P.run_dir, 'maze.txt');
        maze_write(S.maze, maze_file);
        truth = fullfile(P.run_dir, 'truth.csv');
        sd = fullfile(P.run_dir, 'sd');
        if isfolder(sd), rmdir(sd, 's'); end
        args = sprintf('run --maze "%s" --ops "%s" --out "%s" --out-every 10 --limit-ms %d --seed %d', ...
                       maze_file, ef_ops.Value, truth, round(ef_limit.Value * 1000), ef_seed.Value);
        if cb_sd.Value
            args = sprintf('%s --sd-dir "%s"', args, sd);
        end
        % フラッシュ(探索の地図)は走らせ終えても残す。探索の後に最短走行を走らせられる(記録 18)
        args = sprintf('%s --flash "%s"', args, fullfile(P.run_dir, 'flash.bin'));
        ta_out.Value = {'走らせています…'}; drawnow;
        stdout_file = fullfile(P.run_dir, 'stdout.txt');
        [~, err] = system(sprintf('"%s" %s > "%s"', P.exe, args, stdout_file));
        fw_out = string(fileread(stdout_file));
        err_lines = splitlines(string(err));
        summary = err_lines(startsWith(err_lines, "end:"));   % 終わった理由を先頭に
        ta_out.Value = [summary; err_lines; "---- ファームウェアの printf ----"; splitlines(fw_out)];
        load_truth(truth);
    end

    % ---- 再生 ----
    function load_truth(path)
        if ~isfile(path), return; end
        S.T = readtable(path);
        if isempty(S.T), return; end
        sl.Limits = [S.T.t_ms(1) S.T.t_ms(end)] / 1000;
        span = diff(sl.Limits);
        step = 10 ^ floor(log10(max(span, 1) / 2)) * 2;          % 目盛りは 5〜10 本くらい
        sl.MajorTicks = (ceil(sl.Limits(1) / step):floor(sl.Limits(2) / step)) * step;
        sl.MinorTicks = [];
        sl.Value = sl.Limits(2);
        crash = S.T.contact == 2;
        h.crash.XData = S.T.x_mm(crash); h.crash.YData = S.T.y_mm(crash);
        seek_time(sl.Value);
    end

    function seek_time(t)
        if isempty(S.T), return; end
        [~, k] = min(abs(S.T.t_ms / 1000 - t));
        S.k = k;
        draw_frame();
    end

    function on_slide(v)
        stop_play();
        seek_time(v);
    end

    function draw_frame()
        k = S.k; T = S.T;
        h.trail.XData = T.x_mm(1:k); h.trail.YData = T.y_mm(1:k);
        th = deg2rad(T.theta_deg(k));
        R = [cos(th) -sin(th); sin(th) cos(th)];
        o = (R * S.geo.outline')' + [T.x_mm(k) T.y_mm(k)];
        h.robot.XData = o(:, 1); h.robot.YData = o(:, 2);
        ray = [T.ray_l(k) T.ray_fl(k) T.ray_fr(k) T.ray_r(k)];
        rx = []; ry = [];
        for i = 1:4
            s0 = (R * S.geo.sensor(i, 1:2)')' + [T.x_mm(k) T.y_mm(k)];
            a = th + deg2rad(S.geo.sensor(i, 3));
            s1 = s0 + ray(i) * [cos(a) sin(a)];
            rx = [rx s0(1) s1(1) NaN]; ry = [ry s0(2) s1(2) NaN]; %#ok<AGROW>
        end
        h.rays.XData = rx; h.rays.YData = ry;
        lbl_t.Text = sprintf('t = %.2f s', T.t_ms(k) / 1000);
        lbl_ad.Text = sprintf('L %4d  FL %4d  FR %4d  R %4d   v %5.0f mm/s', T.ad_l(k), T.ad_fl(k), T.ad_fr(k), ...
                              T.ad_r(k), T.v_mm_s(k));
        sl.Value = min(max(T.t_ms(k) / 1000, sl.Limits(1)), sl.Limits(2));
    end

    function on_play()
        if ~isempty(S.timer) && isvalid(S.timer)
            stop_play();
            return;
        end
        if isempty(S.T), return; end
        if S.k >= height(S.T), S.k = 1; end
        bt_play.Text = '❚❚';
        S.timer = timer('Period', 0.05, 'ExecutionMode', 'fixedRate', 'TimerFcn', @(~, ~) tick());
        start(S.timer);
    end

    function tick()
        if ~isvalid(fig) || isempty(S.T), stop_play(); return; end
        rate = str2double(erase(dd_rate.Value, '×'));
        dt_ms = S.T.t_ms(min(2, height(S.T))) - S.T.t_ms(1);
        S.k = min(height(S.T), S.k + max(1, round(rate * 50 / max(dt_ms, 1))));
        draw_frame();
        if S.k >= height(S.T), stop_play(); end
    end

    function stop_play()
        if ~isempty(S.timer) && isvalid(S.timer)
            stop(S.timer); delete(S.timer);
        end
        S.timer = [];
        if isvalid(bt_play), bt_play.Text = '▶'; end
    end

    function on_close()
        stop_play();
        delete(fig);
    end
end

% =====================================================================
% 迷路: north(y+1, x+1) = 区画 (x, y) の北の壁、east(y+1, x+1) = 東の壁。外周は常に壁
function m = maze_empty()
m.north = false(16, 16); m.east = false(16, 16);
end

function m = maze_read(path)
L = splitlines(fileread(path));
m = maze_empty();
for y = 0:15
    rn = 2 * (15 - y) + 1;           % この区画の北の壁の行(1 から数える)
    rc = rn + 1;
    for x = 0:15
        c = 4 * x + 1;
        if numel(L{rn}) >= c + 2 && L{rn}(c + 2) == '-', m.north(y + 1, x + 1) = true; end
        if numel(L{rc}) >= c + 4 && L{rc}(c + 4) == '|', m.east(y + 1, x + 1) = true; end
    end
end
end

function maze_write(m, path)
fid = fopen(path, 'w');
for y = 15:-1:0
    s = '+';
    for x = 0:15
        if y == 15 || m.north(y + 1, x + 1), s = [s '---+']; else, s = [s '   +']; end %#ok<AGROW>
    end
    fprintf(fid, '%s\n', s);
    s = '|';
    for x = 0:15
        if x == 15 || m.east(y + 1, x + 1), s = [s '   |']; else, s = [s '    ']; end %#ok<AGROW>
    end
    fprintf(fid, '%s\n', s);
end
fprintf(fid, '+%s\n', repmat('---+', 1, 16));
fclose(fid);
end

function [x, y] = maze_lines(m)
S = 180; x = []; y = [];
seg = @(x0, y0, x1, y1) deal([x0 x1 NaN], [y0 y1 NaN]);
for cy = 0:15
    for cx = 0:15
        if cy == 15 || m.north(cy + 1, cx + 1)
            [a, b] = seg(cx * S, (cy + 1) * S, (cx + 1) * S, (cy + 1) * S); x = [x a]; y = [y b]; %#ok<AGROW>
        end
        if cx == 15 || m.east(cy + 1, cx + 1)
            [a, b] = seg((cx + 1) * S, cy * S, (cx + 1) * S, (cy + 1) * S); x = [x a]; y = [y b]; %#ok<AGROW>
        end
    end
end
x = [x 0 16 * S NaN 0 0 NaN]; y = [y 0 0 NaN 0 16 * S NaN];   % 外周の南と西
end

% ---- ファームウェアから読む ----
function fw = fw_root(sim_dir)
f = fullfile(sim_dir, 'fw_root.local');
fw = fullfile(sim_dir, '..', '..');
if isfile(f)
    t = strtrim(splitlines(fileread(f)));
    if ~isempty(t{1}), fw = t{1}; end
end
end

function menus = read_menus(fw)
% mode_ui.c の s_menus と、モードの配列を読む
src = fileread(fullfile(fw, 'Core', 'Src', 'app', 'mode_ui.c'), 'Encoding', 'UTF-8');
arrays = containers.Map();
tok = regexp(src, 'static const RobotMode (\w+)\[\]\s*=\s*\{([^}]*)\};', 'tokens');
for k = 1:numel(tok)
    names = regexp(tok{k}{2}, 'MODE_(\w+)', 'tokens');
    arrays(tok{k}{1}) = cellfun(@(c) c{1}, names, 'UniformOutput', false);
end
body = regexp(src, 'static const ModeMenu s_menus\[\]\s*=\s*\{(.*?)\n\};', 'tokens', 'once');
ent = regexp(body{1}, '\{\s*"([^"]+)"\s*,\s*(\w+)\s*,', 'tokens');
menus = struct('name', {}, 'modes', {});
for k = 1:numel(ent)
    menus(end + 1) = struct('name', ent{k}{1}, 'modes', {arrays(ent{k}{2})}); %#ok<AGROW>
end
end


function G = read_geometry(exe)
G.outline = [-37.66 -35; 62.34 -35; 62.34 35; -37.66 35];   % ビルドの前の仮の形
G.sensor = [56.16 -15.29 60; 38.59 30.17 7; 38.59 -30.17 -7; 56.16 15.29 -60];
if ~isfile(exe), return; end
[st, out] = system(sprintf('"%s" geometry', exe));
if st ~= 0, return; end
L = splitlines(strtrim(out));
o = []; s = [];
for k = 1:numel(L)
    p = strsplit(L{k}, ',');
    if strcmp(p{1}, 'outline'), o(end + 1, :) = str2double(p(2:3)); end %#ok<AGROW>
    if strcmp(p{1}, 'sensor'), s(end + 1, :) = str2double(p(3:5)); end %#ok<AGROW>
end
if ~isempty(o), G.outline = o; end
if size(s, 1) == 4, G.sensor = s; end
end

function sh = find_sh()
cands = {'C:\Program Files\Git\bin\sh.exe', 'C:\Program Files\Git\usr\bin\sh.exe', 'C:\Program Files (x86)\Git\bin\sh.exe'};
for k = 1:numel(cands)
    if isfile(cands{k}), sh = cands{k}; return; end
end
error('plant_sim_gui:sh', 'Git Bash の sh.exe が見つからない');
end
