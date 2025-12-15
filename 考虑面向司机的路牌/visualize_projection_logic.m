%% visualize_projection_final.m
% 独立脚本：固定巡检点边缘投影可视化与数据导出
% 
% 核心功能升级：
% 1. [数据导出] 将所有最终位于边缘的巡检点（包含原始边缘点+投影后的路面点）
%    保存为 'final_edge_points_collection.csv'。
% 2. [三维投影] 实现了 3D 投影逻辑：在计算 2D (x,y) 投影的同时，
%    根据几何比例线性插值计算 Z 轴高度，确保点准确落在边缘的 3D 线上。
% 3. [完美复刻] 保持所有绘图元素与原需求一致。

clear; clc; close all;

%% ========================================================================
%  Step 0: 参数设置与数据加载
% ========================================================================
fprintf('正在初始化环境...\n');

GIS_File = 'gis.csv';
Fixed_Point_File = 'fixed_inspection_points.csv';
Export_File = 'final_edge_points_collection.csv'; % [新] 导出文件名
Num_Subsections = 50; 

if ~isfile(GIS_File) || ~isfile(Fixed_Point_File)
    error('缺少数据文件');
end

% 1. 读取 GIS
data_road = readtable(GIS_File);
x = data_road.x; y = data_road.y; z = data_road.z;
[x_sorted, sort_idx] = sort(x);
y_sorted = y(sort_idx);
rz_sorted = z(sort_idx); % [新] 需要 Z 轴数据

% 2. 读取固定点
data_fixed = readtable(Fixed_Point_File);
Fixed_Points = [data_fixed.x, data_fixed.y, data_fixed.z]; 

%% ========================================================================
%  Step 1: 重建环境元素 (保持不变)
% ========================================================================
fprintf('正在复现背景环境...\n');

x_min = min(x); x_max = max(x);
x_edges = linspace(x_min, x_max, Num_Subsections + 1);

Supp_Inspection_Points = [];
Center_Line_Points = [];

for k = 1:Num_Subsections
    x_start = x_edges(k); x_end = x_edges(k+1);
    idx_bin = (x_sorted >= x_start) & (x_sorted < x_end);
    pts_x = x_sorted(idx_bin); pts_y = y_sorted(idx_bin);
    
    if isempty(pts_x), continue; end
    
    center_point = [mean(pts_x), mean(pts_y)];
    Center_Line_Points = [Center_Line_Points; center_point];
    
    idx_upper = pts_y > center_point(2);
    idx_lower = pts_y <= center_point(2);
    upper_pts = [pts_x(idx_upper), pts_y(idx_upper)];
    lower_pts = [pts_x(idx_lower), pts_y(idx_lower)];
    
    if ~isempty(upper_pts)
        dists = sqrt((upper_pts(:,1)-center_point(1)).^2 + (upper_pts(:,2)-center_point(2)).^2);
        [~, max_id] = max(dists);
        Supp_Inspection_Points = [Supp_Inspection_Points; upper_pts(max_id, :)];
    end
    if ~isempty(lower_pts)
        dists = sqrt((lower_pts(:,1)-center_point(1)).^2 + (lower_pts(:,2)-center_point(2)).^2);
        [~, max_id] = max(dists);
        Supp_Inspection_Points = [Supp_Inspection_Points; lower_pts(max_id, :)];
    end
end

[~, sort_cl] = sort(Center_Line_Points(:,1));
Center_Line_Points = Center_Line_Points(sort_cl, :);

% 计算交点
Intersections = [];
for i = 1:size(Supp_Inspection_Points, 1)-1
    p1 = Supp_Inspection_Points(i, :); p2 = Supp_Inspection_Points(i+1, :);
    for j = 1:size(Center_Line_Points, 1)-1
        c1 = Center_Line_Points(j, :); c2 = Center_Line_Points(j+1, :);
        if min(p1(1), p2(1)) > max(c1(1), c2(1)) || max(p1(1), p2(1)) < min(c1(1), c2(1)), continue; end
        [xi, yi, tf] = segment_intersect_simple(p1, p2, c1, c2);
        if tf, Intersections = [Intersections; xi, yi]; end
    end
end

%% ========================================================================
%  Step 2: 构建 3D 边缘几何模型 (包含 Z 轴)
% ========================================================================
fprintf('正在构建 3D 边缘几何模型...\n');

Upper_Edge_Polyline = [];
Lower_Edge_Polyline = [];

Fine_Sections = 1000; 
x_fine = linspace(min(x), max(x), Fine_Sections + 1);

for k = 1:Fine_Sections
    idx = (x_sorted >= x_fine(k)) & (x_sorted < x_fine(k+1));
    if ~any(idx), continue; end
    sub_x = x_sorted(idx); sub_y = y_sorted(idx); sub_z = rz_sorted(idx);
    
    [~, max_id] = max(sub_y);
    [~, min_id] = min(sub_y);
    
    % [新] 存储 x, y, z 三维坐标
    Upper_Edge_Polyline = [Upper_Edge_Polyline; sub_x(max_id), sub_y(max_id), sub_z(max_id)];
    Lower_Edge_Polyline = [Lower_Edge_Polyline; sub_x(min_id), sub_y(min_id), sub_z(min_id)];
end

%% ========================================================================
%  Step 3: 绘图、计算投影与数据收集 (核心功能)
% ========================================================================
fprintf('正在计算投影并导出数据...\n');

figure('Name', 'Perfect Projection Visualization (Full View)', 'Color', 'w', 'Position', [50, 50, 1500, 900]);
hold on; axis equal; grid on;

% 绘制背景元素
scatter(x(1:5:end), y(1:5:end), 2, [0.8 0.9 0.8], 'filled', 'HandleVisibility', 'off');
plot(Center_Line_Points(:,1), Center_Line_Points(:,2), 'g--', 'LineWidth', 1.2, 'DisplayName', 'Center Line');
plot(Supp_Inspection_Points(:,1), Supp_Inspection_Points(:,2), 'r-', 'LineWidth', 1.0, 'HandleVisibility', 'off');
scatter(Supp_Inspection_Points(:,1), Supp_Inspection_Points(:,2), 20, 'r', '*', 'DisplayName', 'Supp Points');
if ~isempty(Intersections)
    plot(Intersections(:,1), Intersections(:,2), 'go', 'MarkerSize', 5, 'LineWidth', 1.0, 'DisplayName', 'Crossing Point');
end

% 投影与数据收集
Proj_Threshold = 0.5; 
Purple_Color = [0.6 0 0.8];

Leg_Original = false;
Leg_Projected = false;

% [新] 用于存储最终所有边缘点的矩阵
All_Final_Edge_Points = zeros(size(Fixed_Points, 1), 3); 

for i = 1:size(Fixed_Points, 1)
    P_curr = Fixed_Points(i, :); % 包含 z
    
    % 计算到上下边缘的投影
    % 传入 3D 边缘线，函数内部处理 Z 轴插值
    [dist_up, proj_up] = point_to_polyline_dist_3d(P_curr, Upper_Edge_Polyline);
    [dist_down, proj_down] = point_to_polyline_dist_3d(P_curr, Lower_Edge_Polyline);
    
    if dist_up < dist_down
        min_dist = dist_up;
        P_target = proj_up; % 这是一个 3D 点 [x, y, z]
    else
        min_dist = dist_down;
        P_target = proj_down;
    end
    
    if min_dist > Proj_Threshold
        % A. 在路面上 -> 需要投影
        % 1. 绘制原始点 (黑色实心方块)
        h1 = scatter(P_curr(1), P_curr(2), 30, 'k', 's', 'filled');
        if ~Leg_Original, h1.DisplayName = 'Fixed Points (On Road)'; Leg_Original=true; else, h1.HandleVisibility='off'; end
        
        % 2. 绘制虚线
        plot([P_curr(1), P_target(1)], [P_curr(2), P_target(2)], 'k--', 'LineWidth', 0.8, 'HandleVisibility', 'off');
        
        % 3. 绘制目标点 (紫色空心方框)
        h2 = scatter(P_target(1), P_target(2), 40, Purple_Color, 's', 'LineWidth', 1.5);
        if ~Leg_Projected, h2.DisplayName = 'Projected on Edge'; Leg_Projected=true; else, h2.HandleVisibility='off'; end
        
        % [收集数据] 保存投影后的新坐标
        All_Final_Edge_Points(i, :) = P_target;
        
    else
        % B. 已经在边缘上 -> 保持不变
        % 1. 绘制点 (紫色空心方框，表示它已经是合格的边缘点)
        h3 = scatter(P_curr(1), P_curr(2), 40, Purple_Color, 's', 'LineWidth', 1.5);
        if ~Leg_Projected, h3.DisplayName = 'Projected on Edge'; Leg_Projected=true; else, h3.HandleVisibility='off'; end
        
        % [收集数据] 保存原始坐标
        All_Final_Edge_Points(i, :) = P_curr;
    end
end

title('Full View: Inspection Points & Vertical Projections');
xlabel('Longitude (m)'); ylabel('Latitude (m)');
legend('Location', 'bestoutside');
axis tight;

% --- Step 4: 导出数据 ---
T_export = table(All_Final_Edge_Points(:,1), All_Final_Edge_Points(:,2), All_Final_Edge_Points(:,3), ...
    'VariableNames', {'x', 'y', 'z'});
writetable(T_export, Export_File);

fprintf('绘图完成。\n');
fprintf('数据导出成功：共 %d 个点已保存至 %s\n', size(All_Final_Edge_Points,1), Export_File);

%% ========================================================================
%  数学函数库 (升级版：支持 Z 轴插值)
% ========================================================================
function [xi, yi, tf] = segment_intersect_simple(P1, P2, P3, P4)
    xi=0; yi=0; tf=false;
    x1=P1(1); y1=P1(2); x2=P2(1); y2=P2(2);
    x3=P3(1); y3=P3(2); x4=P4(1); y4=P4(2);
    denom = (y4-y3)*(x2-x1) - (x4-x3)*(y2-y1);
    if abs(denom)<1e-10, return; end
    ua = ((x4-x3)*(y1-y3) - (y4-y3)*(x1-x3))/denom;
    ub = ((x2-x1)*(y1-y3) - (y2-y1)*(x1-x3))/denom;
    if ua>=0 && ua<=1 && ub>=0 && ub<=1
        xi = x1 + ua*(x2-x1); yi = y1 + ua*(y2-y1); tf=true;
    end
end

function [min_d, P_proj] = point_to_polyline_dist_3d(P, Polyline)
    min_d = inf;
    P_proj = Polyline(1, :);
    
    for k = 1:size(Polyline, 1)-1
        A = Polyline(k, :); 
        B = Polyline(k+1, :);
        
        % 计算点到 3D 线段的投影 (投影基于 X-Y 平面距离，Z 轴跟随插值)
        [d, Q] = point_to_segment_3d_interp(P, A, B);
        
        if d < min_d
            min_d = d;
            P_proj = Q;
        end
    end
end

function [d, Q] = point_to_segment_3d_interp(P, A, B)
    % 仅使用 X, Y 计算投影几何位置
    vec_AB_2d = B(1:2) - A(1:2);
    vec_AP_2d = P(1:2) - A(1:2);
    
    len_AB_sq = sum(vec_AB_2d.^2);
    
    if len_AB_sq == 0
        Q = A; d = norm(P(1:2) - A(1:2)); return;
    end
    
    t = dot(vec_AP_2d, vec_AB_2d) / len_AB_sq;
    
    % 限制 t 在 [0, 1] 之间 (线段内)
    t_clamped = max(0, min(1, t));
    
    % 计算 Q 的 X, Y
    Q_xy = A(1:2) + t_clamped * vec_AB_2d;
    
    % 关键：根据 t 插值计算 Q 的 Z 坐标
    % 这样保证投影点完美落在边缘的 3D 线条上
    Q_z = A(3) + t_clamped * (B(3) - A(3));
    
    Q = [Q_xy, Q_z];
    
    % 返回 2D 距离用于判断远近
    d = norm(P(1:2) - Q(1:2));
end