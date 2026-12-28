%% rover_astar_sim.m
% จำลองการวางแผนเส้นทาง P0 / P1 / P2 ด้วย A* บน DEM สังเคราะห์
% (ยังไม่ใช่ข้อมูล LRO จริง — ใช้ฝึกและทดสอบโค้ดก่อน)
%
% วิธีใช้: เปิดไฟล์นี้ใน MATLAB แล้วกด Run (F5)
%         หรือคลิกใน section แล้วกด Ctrl+Enter เพื่อรันทีละ section
% ฟังก์ชันย่อย (astar, hasLOS, ...) อยู่ท้ายไฟล์

clear; clc; close all;

%% 1) พารามิเตอร์ (ลองแก้ตรงนี้ได้เลย)
res      = 2;          % ขนาดช่อง grid [m ต่อช่อง]
n        = 100;        % grid n x n ช่อง -> พื้นที่ 200 m x 200 m
maxSlope = 10;         % เป้าหมายความชันของรถตอนนี้ [deg] (ตรงกับ rover_astar_lro.m แก้เมื่อทดสอบแผ่นเอียงแล้ว)
inflate  = 1;          % ขยายสิ่งกีดขวางออกกี่ช่อง เผื่อขนาดตัวรถ
lander   = [15 100];   % ตำแหน่ง lander/สถานีฐาน [x y] หน่วย m
hLander  = 3;          % ความสูงเสาอากาศ lander [m]
hRover   = 0.5;        % ความสูงเสาอากาศบนรถ [m]
startXY  = [20 20];    % จุดเริ่ม [x y] m
goalXY   = [180 180];  % จุดหมาย [x y] m

% น้ำหนัก cost:  J = wd*D + wt*T + wc*C   เขียนเป็น [wd wt wc]
% (ค่าตัวอย่างเท่านั้น ของจริงต้องจูนบนแผนที่ชุดแยก แล้วล็อกค่าก่อนทดสอบ)
W.P0 = [1 0 0];        % สั้นที่สุด
W.P1 = [1 5 0];        % เลี่ยงที่ชัน
W.P2 = [1 5 3];        % เลี่ยงที่ชัน + เลี่ยงจุดที่มองไม่เห็น lander

%% 2) สร้าง DEM สังเคราะห์ (เนิน + หลุมอุกกาบาต + ผิวขรุขระ)
rng(1);                                % สุ่มแล้วได้ผลเดิมทุกครั้ง
[X, Y] = meshgrid((0:n-1) * res);      % X ตามคอลัมน์, Y ตามแถว [m]
Z = zeros(n);

hills = [100 105 25 22;                % [cx cy ความสูง(m) ความกว้าง sigma(m)]
          55 150 10 15;
         150  55  8 18];
for k = 1:size(hills, 1)
    Z = Z + hills(k,3) * exp(-((X - hills(k,1)).^2 + (Y - hills(k,2)).^2) / (2 * hills(k,4)^2));
end

craters = [ 60  60 4 14;               % [cx cy ความลึก(m) รัศมี(m)]
           150 140 3 10];
for k = 1:size(craters, 1)
    r = hypot(X - craters(k,1), Y - craters(k,2));
    d = craters(k,3);  R = craters(k,4);
    bowl = -d * (1 - (r / R).^2) .* (r < R);           % แอ่งกลางหลุม
    rim  = 0.3 * d * exp(-((r - R) / (0.25 * R)).^2);  % ขอบหลุมที่นูนขึ้น
    Z = Z + bowl + rim;
end

Z = Z + 0.4 * conv2(randn(n), ones(5) / 25, 'same'); % ผิวขรุขระเล็กน้อย

%% 3) ความชัน -> พื้นที่ห้ามเข้า (no-go) และ cost ภูมิประเทศ T
[gx, gy] = gradient(Z, res);           % ความชันในแกน x และ y (dz/dx, dz/dy)
slope = atand(hypot(gx, gy));          % มุมความชัน [deg]

noGo = slope > maxSlope;
if inflate > 0
    noGo = conv2(double(noGo), ones(2*inflate + 1), 'same') > 0;  % ขยายขอบ
end

T = min(slope / maxSlope, 1).^2;       % 0 = ราบ ... 1 = ชันเกือบถึงขีดจำกัด

%% 4) Line-of-sight จาก lander  ->  C = 1 ถ้ามองไม่เห็น, 0 ถ้ามองเห็น
L  = xy2rc(lander, res, n);            % [แถว คอลัมน์] ของ lander
zL = Z(L(1), L(2)) + hLander;
C  = zeros(n);
for r = 1:n
    for c = 1:n
        C(r, c) = ~hasLOS(Z, L, [r c], zL, hRover);
    end
end
fprintf('No-go area: %.1f %%,  no-LOS area: %.1f %%\n', 100*mean(noGo(:)), 100*mean(C(:)));

%% 5) รัน A* ทั้ง 3 แบบ แล้วเทียบผล
s = xy2rc(startXY, res, n);
g = xy2rc(goalXY,  res, n);
if noGo(s(1), s(2)) || noGo(g(1), g(2))
    error('จุดเริ่มหรือจุดหมายอยู่ในพื้นที่ห้ามเข้า ลองย้ายตำแหน่ง');
end

names = {'P0', 'P1', 'P2'};
paths = cell(1, 3);
results = array2table(nan(3, 6), 'RowNames', names, 'VariableNames', ...
    {'Length_m', 'MaxSlope_deg', 'MeanSlope_deg', 'NoLOS_pct', 'T_cost', 'C_cost'});

for p = 1:3
    tic;
    [path, nExp] = astar(noGo, T, C, s, g, res, W.(names{p}));
    fprintf('%s: expanded %d cells in %.2f s\n', names{p}, nExp, toc);
    paths{p} = path;
    if isempty(path)
        fprintf('  -> %s หาเส้นทางไม่เจอ\n', names{p});
    else
        results{p, :} = pathMetrics(path, slope, T, C, res);
    end
end
disp(results);

%% 6) วาดผล
outDir = fileparts(mfilename('fullpath'));
ax = (0:n-1) * res;
cols = [0.85 0.20 0.20; 0.15 0.45 0.90; 0.10 0.65 0.30];   % P0 แดง, P1 น้ำเงิน, P2 เขียว
toXY = @(p) [(p(:,2) - 1) * res, (p(:,1) - 1) * res];      % [แถว คอลัมน์] -> [x y] m

% รูป 1: ชั้นข้อมูล 3 ชั้น
f1 = figure('Name', 'Layers', 'Position', [50 100 1500 450]);
a1 = subplot(1, 3, 1); imagesc(ax, ax, Z); axis xy equal tight; colorbar; colormap(a1, parula);
title('DEM (m)'); xlabel('x (m)'); ylabel('y (m)');
a2 = subplot(1, 3, 2); imagesc(ax, ax, slope); axis xy equal tight; colorbar; colormap(a2, hot);
hold on; contour(X, Y, double(noGo), [0.5 0.5], 'c', 'LineWidth', 1.2);
title(sprintf('Slope (deg) - cyan = no-go > %d deg', maxSlope)); xlabel('x (m)');
a3 = subplot(1, 3, 3); imagesc(ax, ax, C); axis xy equal tight; colormap(a3, [1 1 1; 0.55 0.55 0.55]);
hold on; plot(lander(1), lander(2), 'k^', 'MarkerFaceColor', 'y', 'MarkerSize', 10);
title('LOS to lander - gray = no LOS'); xlabel('x (m)');
exportgraphics(f1, fullfile(outDir, 'fig1_layers.png'), 'Resolution', 150);

% รูป 2: เส้นทางทั้ง 3 แบบบนแผนที่ความชัน
f2 = figure('Name', 'Routes', 'Position', [100 100 750 700]);
imagesc(ax, ax, slope); axis xy equal tight; colormap(gray); cb = colorbar; cb.Label.String = 'slope (deg)';
hold on;
[~, hNo]  = contour(X, Y, double(noGo), [0.5 0.5], 'y',  'LineWidth', 1.5);
[~, hLos] = contour(X, Y, C,            [0.5 0.5], 'm--', 'LineWidth', 1.2);
hP = gobjects(1, 3);
for p = 1:3
    if ~isempty(paths{p})
        xy = toXY(paths{p});
        hP(p) = plot(xy(:,1), xy(:,2), '-', 'Color', cols(p,:), 'LineWidth', 2.5);
    end
end
hL = plot(lander(1), lander(2), 'k^', 'MarkerFaceColor', 'y', 'MarkerSize', 11);
plot(startXY(1), startXY(2), 'wo', 'MarkerFaceColor', 'g', 'MarkerSize', 10);
plot(goalXY(1),  goalXY(2),  'wp', 'MarkerFaceColor', 'r', 'MarkerSize', 14);
ok = isgraphics(hP);
legend([hP(ok), hNo, hLos, hL], [names(ok), {'no-go edge', 'LOS edge', 'lander'}], 'Location', 'southeast');
title('A* routes: P0 shortest / P1 terrain / P2 terrain + comm'); xlabel('x (m)'); ylabel('y (m)');
exportgraphics(f2, fullfile(outDir, 'fig2_routes.png'), 'Resolution', 150);

% รูป 3: มุมมอง 3 มิติ
f3 = figure('Name', '3D', 'Position', [150 100 900 650]);
surf(X, Y, Z, slope, 'EdgeColor', 'none'); colormap(parula); hold on;
for p = 1:3
    if ~isempty(paths{p})
        xy  = toXY(paths{p});
        idx = sub2ind([n n], paths{p}(:,1), paths{p}(:,2));
        plot3(xy(:,1), xy(:,2), Z(idx) + 0.5, '-', 'Color', cols(p,:), 'LineWidth', 3);
    end
end
view(-35, 55); axis tight; camlight; lighting gouraud;
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)'); title('DEM 3D + routes (color = slope)');
exportgraphics(f3, fullfile(outDir, 'fig3_3d.png'), 'Resolution', 150);

% =====================================================================
%                          ฟังก์ชันย่อย
% =====================================================================

function rc = xy2rc(xy, res, n)
% แปลงพิกัด [x y] (m) เป็น [แถว คอลัมน์] ของ grid
    rc = [round(xy(2) / res) + 1, round(xy(1) / res) + 1];
    rc = min(max(rc, 1), n);
end

function ok = hasLOS(Z, a, b, zA, hB)
% เช็กว่าเส้นตรงจากเสาอากาศที่ช่อง a ไปยังเสาอากาศที่ช่อง b ถูกพื้นบังหรือไม่
    zB = Z(b(1), b(2)) + hB;
    m  = max(abs(b - a));                 % จำนวนจุดที่สุ่มเช็กตามเส้น
    if m < 2, ok = true; return; end
    t  = (1:m-1) / m;
    rr = round(a(1) + t * (b(1) - a(1)));
    cc = round(a(2) + t * (b(2) - a(2)));
    ground = Z(sub2ind(size(Z), rr, cc)); % ความสูงพื้นตามเส้น
    ray    = zA + t * (zB - zA);          % ความสูงของเส้นสัญญาณ
    ok = all(ground < ray);
end

function [path, nExpanded] = astar(noGo, T, C, s, g, res, w)
% A* บน grid 8 ทิศ
% cost ต่อก้าว = wd*d + wt*d*T_เฉลี่ย + wc*d*C_เฉลี่ย  (d = ระยะของก้าวนั้น)
% heuristic = wd * ระยะเส้นตรงถึงเป้าหมาย -> ไม่เกินค่าจริง (admissible)
    [nr, nc] = size(noGo);
    N = nr * nc;
    gCost    = inf(N, 1);
    fCost    = inf(N, 1);
    parent   = zeros(N, 1);
    isOpen   = false(N, 1);
    isClosed = false(N, 1);

    si = sub2ind([nr nc], s(1), s(2));
    gi = sub2ind([nr nc], g(1), g(2));
    h  = @(r, c) w(1) * res * hypot(r - g(1), c - g(2));

    gCost(si) = 0;
    fCost(si) = h(s(1), s(2));
    isOpen(si) = true;
    moves = [-1 0; 1 0; 0 -1; 0 1; -1 -1; -1 1; 1 -1; 1 1];
    nExpanded = 0;

    while any(isOpen)
        % เลือกช่องใน open set ที่ f ต่ำที่สุด
        fOpen = fCost;  fOpen(~isOpen) = inf;
        [~, cur] = min(fOpen);
        if cur == gi, break; end
        isOpen(cur) = false;  isClosed(cur) = true;
        nExpanded = nExpanded + 1;
        [r, c] = ind2sub([nr nc], cur);

        for k = 1:8
            r2 = r + moves(k,1);  c2 = c + moves(k,2);
            if r2 < 1 || r2 > nr || c2 < 1 || c2 > nc, continue; end
            if noGo(r2, c2), continue; end
            if k > 4 && (noGo(r, c2) || noGo(r2, c)), continue; end  % ห้ามตัดมุมสิ่งกีดขวาง
            nb = sub2ind([nr nc], r2, c2);
            if isClosed(nb), continue; end

            d = res * hypot(moves(k,1), moves(k,2));
            stepCost = w(1) * d ...
                     + w(2) * d * (T(cur) + T(nb)) / 2 ...
                     + w(3) * d * (C(cur) + C(nb)) / 2;
            gNew = gCost(cur) + stepCost;
            if gNew < gCost(nb)
                gCost(nb)  = gNew;
                fCost(nb)  = gNew + h(r2, c2);
                parent(nb) = cur;
                isOpen(nb) = true;
            end
        end
    end

    if ~isfinite(gCost(gi)), path = []; return; end
    idx = gi;                              % ย้อนรอยจาก goal กลับไป start
    while idx(1) ~= si
        idx = [parent(idx(1)); idx];
    end
    [pr, pc] = ind2sub([nr nc], idx);
    path = [pr pc];
end

function m = pathMetrics(path, slope, T, C, res)
% สรุปตัวชี้วัดของเส้นทาง
    idx = sub2ind(size(slope), path(:,1), path(:,2));
    seg = res * hypot(diff(path(:,1)), diff(path(:,2)));   % ความยาวแต่ละก้าว
    Tm  = (T(idx(1:end-1)) + T(idx(2:end))) / 2;
    Cm  = (C(idx(1:end-1)) + C(idx(2:end))) / 2;
    D   = sum(seg);
    Tc  = sum(seg .* Tm);
    Cc  = sum(seg .* Cm);
    m = [D, max(slope(idx)), mean(slope(idx)), 100 * Cc / D, Tc, Cc];
end
