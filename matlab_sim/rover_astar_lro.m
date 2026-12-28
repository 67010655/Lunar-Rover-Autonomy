%% rover_astar_lro.m
% P0 / P1 / P2 ด้วย A* บน DEM จริงของดวงจันทร์
% ข้อมูล: LOLA 5 m/pixel, Site04 (Shackleton rim) จาก PGDA ของ NASA
%         อ้างอิง Barker et al. (2021), Planetary and Space Science 203
% วิธีใช้: เปิดไฟล์แล้วกด Run (F5)

clear; clc; close all;

%% 1) พารามิเตอร์
here    = fileparts(mfilename('fullpath'));
demFile = fullfile(here, '..', 'Site04_final_adj_5mpp_surf.tif');
% บริเวณที่ตัดมาใช้ (แถวตามไฟล์ แถว 1 = ด้านบน)
% เลือกจากการไล่ดูหน้าต่าง 1 x 1 กม. ทั้งไฟล์ ทีละ 250 ม. โดยดูแค่ภูมิประเทศ ไม่ได้ดูผล P0/P1/P2:
%   พื้นที่ชันเกิน 10 deg < 40 %, ชันเกิน 15 deg >= 3 % (ยังมีสิ่งให้เลี่ยง),
%   no-LOS 20-70 %, แล้วเลือกที่พื้นที่ขับถึงกัน (ที่ 10 deg) ใหญ่ที่สุด
% ของเดิม (2201:2400, 1201:1400) ชันเกิน 10 deg ถึง 86 % รถเราวิ่งไม่ได้
rowWin  = 1051:1250;
colWin  = 3001:3200;

res      = 5;               % m ต่อช่อง (จากไฟล์)
maxSlope = 10;              % deg เป้าหมายความชันของรถตอนนี้ (แก้เมื่อทดสอบแผ่นเอียงแล้ว)
altSlope = 15;              % deg ค่าที่ลองเทียบ ถ้ารถไหวมากกว่าเป้า
inflate  = 1;               % ขยายเขตห้ามเข้า 1 ช่อง
hLander  = 3;               % ความสูงเสาอากาศ lander (m)
hRover   = 0.5;             % ความสูงเสาอากาศบนรถ (m)

% ตำแหน่งที่ "อยากได้" เป็นสัดส่วนของความกว้างพื้นที่ [x y]
% โปรแกรมจะเลื่อนไปช่องที่ใกล้ที่สุดที่ขับถึงกันได้
wantStart  = [0.10  0.10];
wantGoal   = [0.90  0.90];
wantLander = [0.075 0.50];

% น้ำหนัก [wd wt wc] ใช้ชุดเดียวกับแผนที่สมมติ ไม่ได้ปรับตามข้อมูลนี้
W.P0 = [1 0 0];
W.P1 = [1 5 0];
W.P2 = [1 5 3];

%% 2) อ่าน DEM และตัดบริเวณที่ใช้
info = imfinfo(demFile);
d = dir(demFile);
assert(d.bytes >= info.Height * info.Width * info.BitDepth / 8, 'ไฟล์ DEM ไม่ครบ');
Zall = double(imread(demFile));
Z = flipud(Zall(rowWin, colWin));        % กลับแถวให้เหนืออยู่บนเมื่อใช้ axis xy
assert(all(isfinite(Z(:))), 'มีช่องที่ไม่มีข้อมูลในบริเวณนี้');
Z = Z - min(Z(:));                       % ให้จุดต่ำสุดเป็น 0 m
n = size(Z, 1);
[X, Y] = meshgrid((0:n-1) * res);

%% 3) ความชัน, no-go, cost ภูมิประเทศ
[gx, gy] = gradient(Z, res);
slope = atand(hypot(gx, gy));
[noGo, T] = terrainLayers(slope, maxSlope, inflate);

%% 4) เลือก start / goal / lander ในพื้นที่ที่ต่อถึงกัน
main = largestRegion(~noGo);
s = nearestCell(main, wantStart, n);
g = nearestCell(main, wantGoal, n);
L = nearestCell(~noGo, wantLander, n);

%% 5) Line-of-sight จาก lander
zL = Z(L(1), L(2)) + hLander;
C  = zeros(n);
for r = 1:n
    for c = 1:n
        C(r, c) = ~hasLOS(Z, L, [r c], zL, hRover);
    end
end

fprintf('พื้นที่ %d x %d m, ความสูงต่างกัน %.0f m\n', (n-1)*res, (n-1)*res, max(Z(:)));
fprintf('No-go %.1f %%, พื้นที่ที่ขับถึงกันใหญ่สุด %.1f %%, no-LOS %.1f %%\n', ...
        100*mean(noGo(:)), 100*mean(main(:)), 100*mean(C(:)));
toM = @(rc) [(rc(2)-1)*res, (rc(1)-1)*res];
fprintf('start [%d %d] m, goal [%d %d] m, lander [%d %d] m\n', toM(s), toM(g), toM(L));

%% 6) รัน A*
names = {'P0', 'P1', 'P2'};
paths = cell(1, 3);
results = array2table(nan(3, 5), 'RowNames', names, 'VariableNames', ...
    {'Length_m', 'MaxSlope_deg', 'MeanSlope_deg', 'NoLOS_pct', 'LongestNoLOS_m'});
for p = 1:3
    tic;
    paths{p} = astar(noGo, T, C, s, g, res, W.(names{p}));
    fprintf('%s: %.1f s\n', names{p}, toc);
    assert(~isempty(paths{p}), 'หาเส้นทางไม่เจอ');
    results{p, :} = pathMetrics(paths{p}, slope, C, res);
end
disp(results);

% เทียบกับขีดจำกัด altSlope โดยใช้จุดเริ่ม จุดหมาย และ lander เดิม
[noGoAlt, Talt] = terrainLayers(slope, altSlope, inflate);
resultsAlt = results;
for p = 1:3
    pa = astar(noGoAlt, Talt, C, s, g, res, W.(names{p}));
    assert(~isempty(pa), 'หาเส้นทางไม่เจอที่ altSlope');
    resultsAlt{p, :} = pathMetrics(pa, slope, C, res);
end
fprintf('ถ้าขีดจำกัดเป็น %d deg (no-go %.1f %%):\n', altSlope, 100*mean(noGoAlt(:)));
disp(resultsAlt);

outDir = fullfile(here, 'lro');
if ~exist(outDir, 'dir'), mkdir(outDir); end
writetable(results, fullfile(outDir, 'lro_results.csv'), 'WriteRowNames', true);
writetable(resultsAlt, fullfile(outDir, sprintf('lro_results_%ddeg.csv', altSlope)), 'WriteRowNames', true);

%% 7) วาดรูป
ax = (0:n-1) * res;
cols = [0.90 0.15 0.15; 0.10 0.45 0.95; 0.05 0.70 0.25];
toXY = @(p) [(p(:,2) - 1) * res, (p(:,1) - 1) * res];

f1 = newFig([50 100 1500 450]);
a1 = subplot(1, 3, 1); imagesc(ax, ax, Z); axis xy equal tight; colorbar; colormap(a1, parula);
title('LOLA DEM, height above lowest cell (m)'); xlabel('x (m)'); ylabel('y (m)');
a2 = subplot(1, 3, 2); imagesc(ax, ax, slope); axis xy equal tight; colorbar; colormap(a2, hot);
title(sprintf('Slope (deg), no-go > %d deg', maxSlope)); xlabel('x (m)');
a3 = subplot(1, 3, 3); imagesc(ax, ax, C); axis xy equal tight; colormap(a3, [1 1 1; 0.55 0.55 0.55]);
hold on; plot((L(2)-1)*res, (L(1)-1)*res, 'k^', 'MarkerFaceColor', 'y', 'MarkerSize', 10);
title('LOS to lander (gray = no LOS)'); xlabel('x (m)');
exportgraphics(f1, fullfile(outDir, 'lro_fig1_layers.png'), 'Resolution', 150);

f2 = newFig([100 80 900 800]);
imagesc(ax, ax, hillshade(gx, gy)); axis xy equal tight; colormap(gray); hold on;
overlay(ax, noGo, [1.00 0.80 0.00], 0.45);
overlay(ax, C > 0, [0.60 0.20 0.80], 0.22);
hP = gobjects(1, 3);
for p = 1:3
    xy = toXY(paths{p});
    hP(p) = plot(xy(:,1), xy(:,2), '-', 'Color', cols(p,:), 'LineWidth', 2.5);
end
hN = patch(nan, nan, [1.00 0.80 0.00], 'FaceAlpha', 0.45, 'EdgeColor', 'none');
hC = patch(nan, nan, [0.60 0.20 0.80], 'FaceAlpha', 0.22, 'EdgeColor', 'none');
hL = plot((L(2)-1)*res, (L(1)-1)*res, 'k^', 'MarkerFaceColor', 'y', 'MarkerSize', 12);
plot((s(2)-1)*res, (s(1)-1)*res, 'ko', 'MarkerFaceColor', 'g', 'MarkerSize', 11);
plot((g(2)-1)*res, (g(1)-1)*res, 'kp', 'MarkerFaceColor', 'r', 'MarkerSize', 16);
legend([hP, hN, hC, hL], [names, {'no-go (slope)', 'no LOS', 'lander'}], 'Location', 'eastoutside');
title('A* routes on LRO/LOLA DEM, Site04 (1 x 1 km)'); xlabel('x (m)'); ylabel('y (m)');
exportgraphics(f2, fullfile(outDir, 'lro_fig2_routes.png'), 'Resolution', 150);

f3 = newFig([150 100 900 650]);
surf(X, Y, Z, slope, 'EdgeColor', 'none'); colormap(parula); cb = colorbar; cb.Label.String = 'slope (deg)'; hold on;
for p = 1:3
    xy  = toXY(paths{p});
    idx = sub2ind([n n], paths{p}(:,1), paths{p}(:,2));
    plot3(xy(:,1), xy(:,2), Z(idx) + 4, '-', 'Color', cols(p,:), 'LineWidth', 3);
end
view(-35, 55); axis tight; daspect([1 1 0.5]);
xlabel('x (m)'); ylabel('y (m)'); zlabel('height (m)'); title('3D view (height stretched x2)');
exportgraphics(f3, fullfile(outDir, 'lro_fig3_3d.png'), 'Resolution', 150);

% =====================================================================
%                          ฟังก์ชันย่อย
% =====================================================================
function f = newFig(pos)
    f = figure('Position', pos, 'Color', 'w');
    if exist('theme', 'file'), theme(f, 'light'); end
end

function overlay(ax, mask, color, alpha)
    rgb = repmat(reshape(color, 1, 1, 3), size(mask));
    image(ax, ax, rgb, 'AlphaData', alpha * double(mask));
end

function h = hillshade(gx, gy)
% เงาจำลองให้เห็นรูปทรงพื้น (ใช้เพื่อแสดงผลเท่านั้น)
    az = 315; el = 45;
    l = [cosd(el)*sind(az), cosd(el)*cosd(az), sind(el)];
    h = (-gx*l(1) - gy*l(2) + l(3)) ./ sqrt(gx.^2 + gy.^2 + 1);
    h = max(h, 0);
end

function [noGo, T] = terrainLayers(slope, maxSlope, inflate)
    noGo = slope > maxSlope;
    if inflate > 0
        noGo = conv2(double(noGo), ones(2*inflate + 1), 'same') > 0;
    end
    T = min(slope / maxSlope, 1).^2;
end

function main = largestRegion(free)
% หากลุ่มช่องที่ขับถึงกันได้ที่ใหญ่ที่สุด (8 ทิศ ห้ามตัดมุม -> ใช้ 4 ทิศเช็กการต่อกัน)
    left = free;  main = false(size(free));
    k = [0 1 0; 1 1 1; 0 1 0];
    while nnz(left) > nnz(main)
        reg = false(size(free));
        reg(find(left, 1)) = true;
        while true
            grown = conv2(double(reg), k, 'same') > 0 & left;
            if isequal(grown, reg), break; end
            reg = grown;
        end
        if nnz(reg) > nnz(main), main = reg; end
        left = left & ~reg;
    end
end

function rc = nearestCell(mask, want, n)
    [r, c] = find(mask);
    target = 1 + want([2 1]) * (n - 1);          % [แถว คอลัมน์]
    [~, i] = min((r - target(1)).^2 + (c - target(2)).^2);
    rc = [r(i) c(i)];
end

function ok = hasLOS(Z, a, b, zA, hB)
    zB = Z(b(1), b(2)) + hB;
    m  = max(abs(b - a));
    if m < 2, ok = true; return; end
    t  = (1:m-1) / m;
    rr = round(a(1) + t * (b(1) - a(1)));
    cc = round(a(2) + t * (b(2) - a(2)));
    ok = all(Z(sub2ind(size(Z), rr, cc)) < zA + t * (zB - zA));
end

function path = astar(noGo, T, C, s, g, res, w)
    [nr, nc] = size(noGo);
    N = nr * nc;
    gCost = inf(N, 1);  fOpen = inf(N, 1);  parent = zeros(N, 1);  closed = false(N, 1);
    si = sub2ind([nr nc], s(1), s(2));
    gi = sub2ind([nr nc], g(1), g(2));
    h  = @(r, c) w(1) * res * hypot(r - g(1), c - g(2));
    gCost(si) = 0;  fOpen(si) = h(s(1), s(2));
    moves = [-1 0; 1 0; 0 -1; 0 1; -1 -1; -1 1; 1 -1; 1 1];
    while true
        [fmin, cur] = min(fOpen);
        if ~isfinite(fmin) || cur == gi, break; end
        fOpen(cur) = inf;  closed(cur) = true;
        [r, c] = ind2sub([nr nc], cur);
        for k = 1:8
            r2 = r + moves(k,1);  c2 = c + moves(k,2);
            if r2 < 1 || r2 > nr || c2 < 1 || c2 > nc, continue; end
            if noGo(r2, c2), continue; end
            if k > 4 && (noGo(r, c2) || noGo(r2, c)), continue; end
            nb = sub2ind([nr nc], r2, c2);
            if closed(nb), continue; end
            d = res * hypot(moves(k,1), moves(k,2));
            gNew = gCost(cur) + d * (w(1) + w(2) * (T(cur) + T(nb)) / 2 + w(3) * (C(cur) + C(nb)) / 2);
            if gNew < gCost(nb)
                gCost(nb) = gNew;  fOpen(nb) = gNew + h(r2, c2);  parent(nb) = cur;
            end
        end
    end
    if ~isfinite(gCost(gi)), path = []; return; end
    idx = gi;
    while idx(1) ~= si
        idx = [parent(idx(1)); idx]; %#ok<AGROW>
    end
    [pr, pc] = ind2sub([nr nc], idx);
    path = [pr pc];
end

function m = pathMetrics(path, slope, C, res)
    idx = sub2ind(size(slope), path(:,1), path(:,2));
    seg = res * hypot(diff(path(:,1)), diff(path(:,2)));
    Cm  = (C(idx(1:end-1)) + C(idx(2:end))) / 2;
    longest = 0;  run = 0;
    for k = 1:numel(seg)
        if Cm(k) > 0, run = run + seg(k) * Cm(k); else, run = 0; end
        longest = max(longest, run);
    end
    m = [sum(seg), max(slope(idx)), sum(seg .* (slope(idx(1:end-1)) + slope(idx(2:end))) / 2) / sum(seg), ...
         100 * sum(seg .* Cm) / sum(seg), longest];
end
