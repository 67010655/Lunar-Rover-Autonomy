%% rover_astar_batch.m
% รัน P0 / P1 / P2 หลายพื้นที่ x หลายคู่จุดเริ่ม-จุดหมาย บน DEM จริง (Site04)
% เพื่อดูว่า P2 ช่วยได้สม่ำเสมอแค่ไหน  กติกาทั้งหมดกำหนดไว้ก่อนเห็นผล:
%   พื้นที่: 1 x 1 กม. ไม่ทับกัน, ชันเกิน 10 deg < 40 %, ชันเกิน 15 deg >= 3 %, no-LOS 20-70 %
%            เรียงตามขนาดพื้นที่ที่ขับถึงกัน
%   เส้นทาง: สุ่มด้วย seed คงที่ ห่างกันอย่างน้อย minDist
% ฟังก์ชันย่อยคัดลอกจาก rover_astar_lro.m ถ้าแก้ที่นั่นต้องแก้ที่นี่ด้วย

clear; clc; close all;
here     = fileparts(mfilename('fullpath'));
demFile  = fullfile(here, '..', 'Site04_final_adj_5mpp_surf.tif');
res = 5; n = 200; maxSlope = 10; inflate = 1; hLander = 3; hRover = 0.5;
wantLander = [0.075 0.50];
W = [1 0 0; 1 5 0; 1 5 3];        % P0, P1, P2 (ชุดเดียวกับ rover_astar_lro.m)
nAreas = 10; nPairs = 10; minDist = 600;   % m
rng(1);

%% 1) คัดพื้นที่
Zall = double(imread(demFile));
[ax, ay] = gradient(Zall, res);
Sall = atand(hypot(ax, ay));
cand = zeros(0, 3);
for r0 = 1:50:size(Zall,1)-n+1
    for c0 = 1:50:size(Zall,2)-n+1
        sl = Sall(r0:r0+n-1, c0:c0+n-1);
        if mean(sl(:) > 10) < 0.40 && mean(sl(:) > 15) >= 0.03
            ng = terrainLayers(sl, maxSlope, inflate);
            cand(end+1, :) = [r0 c0 mean(largestRegion(~ng), 'all')]; %#ok<SAGROW>
        end
    end
end
cand = sortrows(cand, -3);
fprintf('พื้นที่ผ่านเกณฑ์ความชัน %d แห่ง\n', size(cand, 1));

%% 2) รัน
rows = zeros(0, 18); areas = zeros(0, 4);
for k = 1:size(cand, 1)
    if size(areas, 1) >= nAreas, break; end
    r0 = cand(k,1); c0 = cand(k,2);
    if any(abs(areas(:,1) - r0) < n & abs(areas(:,2) - c0) < n), continue; end
    Z = flipud(Zall(r0:r0+n-1, c0:c0+n-1));
    [gx, gy] = gradient(Z, res);
    slope = atand(hypot(gx, gy));
    [noGo, T] = terrainLayers(slope, maxSlope, inflate);
    main = largestRegion(~noGo);
    L = nearestCell(~noGo, wantLander, n);
    zL = Z(L(1), L(2)) + hLander;
    C = zeros(n);
    for r = 1:n
        for c = 1:n, C(r, c) = ~hasLOS(Z, L, [r c], zL, hRover); end
    end
    if mean(C(:)) < 0.20 || mean(C(:)) > 0.70, continue; end
    areas(end+1, :) = [r0 c0 cand(k,3) mean(C(:))]; %#ok<SAGROW>
    [mr, mc] = find(main);
    for q = 1:nPairs
        while true
            i = randi(numel(mr), 1, 2);
            if res * hypot(diff(mr(i)), diff(mc(i))) >= minDist, break; end
        end
        s = [mr(i(1)) mc(i(1))]; g = [mr(i(2)) mc(i(2))];
        M = zeros(3, 5);
        for p = 1:3
            pa = astar(noGo, T, C, s, g, res, W(p,:));
            assert(~isempty(pa), 'หาเส้นทางไม่เจอ');
            M(p,:) = pathMetrics(pa, slope, C, res);
        end
        rows(end+1, :) = [size(areas,1) q res*hypot(s(1)-g(1), s(2)-g(2)) reshape(M', 1, [])]; %#ok<SAGROW>
    end
    fprintf('area %d: row %d col %d, no-LOS %.0f %%\n', size(areas,1), r0, c0, 100*mean(C(:)));
end

%% 3) บันทึก
outDir = fullfile(here, 'lro', 'batch');
if ~exist(outDir, 'dir'), mkdir(outDir); end
m = {'Length_m','MaxSlope_deg','MeanSlope_deg','NoLOS_pct','LongestNoLOS_m'};
v = [{'Area','Pair','Straight_m'}, strcat('P0_', m), strcat('P1_', m), strcat('P2_', m)];
R = array2table(rows, 'VariableNames', v);
writetable(R, fullfile(outDir, 'batch_routes.csv'));
writetable(array2table(areas, 'VariableNames', {'Row0','Col0','MainFrac','NoLOSFrac'}), fullfile(outDir, 'batch_areas.csv'));

%% 4) รูป: no-LOS ของ P2 เทียบ P0 และ P1 ทีละเส้นทาง
los = @(p) R.([p '_NoLOS_pct']) .* R.([p '_Length_m']) / 100;
f = figure('Position', [100 100 1150 500], 'Color', 'w');
if exist('theme', 'file'), theme(f, 'light'); end
b = {'P0', 'P1'};
for k = 1:2
    subplot(1, 2, k); x = los(b{k}); y = los('P2'); u = max([x; y]) * 1.05;
    plot([0 u], [0 u], 'k--'); hold on;
    scatter(x, y, 30, [0.10 0.45 0.95], 'filled', 'MarkerFaceAlpha', 0.6);
    axis equal; xlim([0 u]); ylim([0 u]); grid on;
    xlabel([b{k} ': distance without LOS (m)']); ylabel('P2: distance without LOS (m)');
    title(['P2 vs ' b{k} ' (below line = P2 better)']);
end
exportgraphics(f, fullfile(outDir, 'batch_noLOS.png'), 'Resolution', 150);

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
