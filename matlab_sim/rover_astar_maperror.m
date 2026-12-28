%% rover_astar_maperror.m
% RQ3: ถ้าแผนที่การสื่อสารที่ใช้วางแผนผิดไปจากจริง P2 ยังช่วยอยู่ไหม
% วางแผน P2 จากแผนที่ LOS ที่คลาดเคลื่อน แล้ววัดผลบนแผนที่ LOS จริง
% ความชันใช้ค่าจริงเสมอ เพื่อแยกดูผลของแผนที่สื่อสารอย่างเดียว (P0, P1 จึงไม่เปลี่ยน)
%   height : ความสูงใน DEM ผิดแบบสุ่มต่อเนื่องกัน ค่าเบี่ยงเบนมาตรฐาน = level (m)
%   shift  : แผนที่เลื่อนไปจากตำแหน่งจริง = level (m) ทิศสุ่ม
%   flip   : แผนที่กลับด้าน 180 องศา ใช้เป็นตัวแทนแผนที่ที่ใช้ไม่ได้เลย
% พื้นที่และเส้นทางเป็นชุดเดียวกับ rover_astar_batch.m (ต้องรันไฟล์นั้นก่อน)
% ฟังก์ชันย่อยคัดลอกจาก rover_astar_batch.m

clear; clc; close all;
here = fileparts(mfilename('fullpath'));
outDir = fullfile(here, 'lro', 'batch');
demFile = fullfile(here, '..', 'Site04_final_adj_5mpp_surf.tif');
res = 5; n = 200; maxSlope = 10; inflate = 1; hLander = 3; hRover = 0.5;
wantLander = [0.075 0.50];
W = [1 0 0; 1 5 0; 1 5 3];
nPairs = 10; minDist = 600; nRep = 3;      % nRep = จำนวนแผนที่ผิดที่สุ่มต่อระดับ
corrCells = 5;                             % ความกว้างของคลื่นความผิดพลาด (ช่อง)
conds = [0 0; 1 0.5; 1 1; 1 2; 1 5; 1 10; 2 10; 2 25; 2 50; 2 100; 3 0];   % [ชนิด ระดับ]
kinds = {'none', 'height', 'shift', 'flip'};

areas = readmatrix(fullfile(outDir, 'batch_areas.csv'));
old   = readtable(fullfile(outDir, 'batch_routes.csv'));
Zall  = double(imread(demFile));
nA = size(areas, 1);

%% 1) เตรียมพื้นที่ และสุ่มเส้นทางชุดเดิม (seed และลำดับเดียวกัน)
rng(1);
D = cell(1, nA);
for a = 1:nA
    r0 = areas(a,1); c0 = areas(a,2);
    Z = flipud(Zall(r0:r0+n-1, c0:c0+n-1));
    [gx, gy] = gradient(Z, res);
    d.Z = Z;  d.slope = atand(hypot(gx, gy));
    [d.noGo, d.T] = terrainLayers(d.slope, maxSlope, inflate);
    d.L = nearestCell(~d.noGo, wantLander, n);
    [mr, mc] = find(largestRegion(~d.noGo));
    d.S = zeros(nPairs, 2); d.G = d.S;
    for q = 1:nPairs
        while true
            i = randi(numel(mr), 1, 2);
            if res * hypot(diff(mr(i)), diff(mc(i))) >= minDist, break; end
        end
        d.S(q,:) = [mr(i(1)) mc(i(1))]; d.G(q,:) = [mr(i(2)) mc(i(2))];
    end
    D{a} = d;
end

%% 2) รันทุกพื้นที่
out = cell(1, nA);
parfor a = 1:nA
    d = D{a}; rs = RandStream('Threefry', 'Seed', 100 + a); rows = zeros(0, 11);
    Ctrue = losMap(d.Z, d.L, hLander, hRover);
    base = zeros(nPairs, 4);
    for q = 1:nPairs
        for p = 1:2
            pa = astar(d.noGo, d.T, Ctrue, d.S(q,:), d.G(q,:), res, W(p,:));
            m = pathMetrics(pa, d.slope, Ctrue, res);
            base(q, 2*p-1:2*p) = [m(1) m(1)*m(4)/100];
        end
    end
    for k = 1:size(conds, 1)
        kind = conds(k,1); lev = conds(k,2);
        reps = 1; if kind == 1 || kind == 2, reps = nRep; end
        for w = 1:reps
            Cplan = Ctrue;
            if kind == 1
                x = -3*corrCells:3*corrCells; ker = exp(-x.^2 / (2*corrCells^2));
                e = conv2(ker, ker, randn(rs, n + 6*corrCells), 'valid');
                e = e * lev / std(e(:));
                Cplan = losMap(d.Z + e, d.L, hLander, hRover);
            elseif kind == 2
                th = 2*pi*rand(rs); v = round(lev / res * [sin(th) cos(th)]);
                Cplan = Ctrue(min(max((1:n) - v(1), 1), n), min(max((1:n) - v(2), 1), n));
            elseif kind == 3
                Cplan = rot90(Ctrue, 2);
            end
            for q = 1:nPairs
                pa = astar(d.noGo, d.T, Cplan, d.S(q,:), d.G(q,:), res, W(3,:));
                m = pathMetrics(pa, d.slope, Ctrue, res);
                rows(end+1, :) = [a q k w mean(Cplan(:) ~= Ctrue(:)) base(q,:) m(1) m(1)*m(4)/100]; %#ok<AGROW>
            end
        end
    end
    out{a} = rows;
end
R = array2table(vertcat(out{:}), 'VariableNames', {'Area','Pair','Cond','Rep','WrongFrac', ...
    'P0_Length_m','P0_NoLOS_m','P1_Length_m','P1_NoLOS_m','P2_Length_m','P2_NoLOS_m'});
R.Kind = kinds(conds(R.Cond,1) + 1)';  R.Level = conds(R.Cond,2);

% ตรวจว่าแผนที่ถูกต้องให้ผลเท่ากับการรันชุดก่อน
z = R(R.Cond == 1, :);
assert(max(abs(z.P0_Length_m - old.P0_Length_m)) < 1e-3 && max(abs(z.P2_Length_m - old.P2_Length_m)) < 1e-3 && ...
       max(abs(z.P2_NoLOS_m - old.P2_NoLOS_pct .* old.P2_Length_m / 100)) < 1e-3, 'ผลไม่ตรงกับ batch_routes.csv');
disp('ตรงกับ batch_routes.csv');
writetable(R, fullfile(outDir, 'maperror_routes.csv'));

%% 3) สรุปและรูป
nC = size(conds, 1); wrong = zeros(nC,1); cut0 = wrong; cut1 = wrong; extra = wrong; worse1 = wrong;
for k = 1:nC
    q = R(R.Cond == k, :);
    wrong(k)  = 100 * mean(q.WrongFrac);
    cut0(k)   = 100 * (1 - sum(q.P2_NoLOS_m) / sum(q.P0_NoLOS_m));
    cut1(k)   = 100 * (1 - sum(q.P2_NoLOS_m) / sum(q.P1_NoLOS_m));
    extra(k)  = 100 * (sum(q.P2_Length_m) / sum(q.P0_Length_m) - 1);
    worse1(k) = 100 * mean(q.P2_NoLOS_m > q.P1_NoLOS_m + 1);
end
Sm = table(kinds(conds(:,1)+1)', conds(:,2), wrong, cut0, cut1, extra, worse1, 'VariableNames', ...
    {'Kind','Level_m','MapWrong_pct','CutVsP0_pct','CutVsP1_pct','ExtraLenVsP0_pct','WorseThanP1_pct'});
disp(Sm); writetable(Sm, fullfile(outDir, 'maperror_summary.csv'));

f = figure('Position', [100 100 1100 450], 'Color', 'w');
if exist('theme', 'file'), theme(f, 'light'); end
ttl = {'Height error in DEM (m, std)', 'Map shift (m)'};
for j = 1:2
    i = [1; find(conds(:,1) == j)]; subplot(1, 2, j);
    plot(1:numel(i), cut0(i), '-o', 1:numel(i), cut1(i), '-s', 'LineWidth', 2); hold on;
    yline(cut0(end), ':', 'useless map, vs P0', 'LineWidth', 1.2); yline(0, 'k-');
    xticks(1:numel(i)); xticklabels(string(conds(i,2))); xlim([0.7 numel(i)+0.3]); ylim([min([0; cut0; cut1])-5, 50]); grid on;
    xlabel(ttl{j}); ylabel('No-LOS distance reduced by P2 (%)'); legend('vs P0', 'vs P1', 'Location', 'southwest');
end
exportgraphics(f, fullfile(outDir, 'maperror.png'), 'Resolution', 150);

function C = losMap(Z, L, hLander, hRover)
    n = size(Z, 1); zL = Z(L(1), L(2)) + hLander; C = zeros(n);
    for r = 1:n
        for c = 1:n, C(r, c) = ~hasLOS(Z, L, [r c], zL, hRover); end
    end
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
