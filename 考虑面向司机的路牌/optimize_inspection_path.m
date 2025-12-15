%% 公路无人机巡检路径优化 (Path Optimization - Fixed Priority Mode)
% 
% 修改说明：
% 1. 输入源变更：读取 'final_edge_points_collection.csv' (包含投影后的边缘点)。
% 2. 优化逻辑变更：实施优先级策略。
%    - [规则1] 固定巡检点 (Type 1) 必须保留。
%    - [规则2] 若 (补充点 vs 固定点) 距离 < 阈值，判定补充点冗余，剔除补充点。
%    - [规则3] 若 (补充点 vs 补充点) 距离 < 阈值，保留更顺路的那个。
%    - [规则4] 若 (固定点 vs 固定点) 距离 < 阈值，两者均保留。
% 3. 输出：最终路径存入 'final_optimized_path.csv'。

clear; clc; close all;

%% ========================================================================
%  Step 0: 参数设置
% ========================================================================
GIS_File = 'gis.csv';
% [修改 1] 读取包含投影点的新文件
Fixed_Point_File = 'final_edge_points_collection.csv'; 
Output_File = 'final_optimized_path.csv';

% DIPH 算法参数 (用于复现补充点)
Num_Subsections = 50; 

% [参数] 距离阈值系数
% 0.2 表示如果两点间距小于平均间距的 20%，则触发冲突检测
Threshold_Coeff = 0.2; 

%% ========================================================================
%  Step 1: 数据准备
% ========================================================================
fprintf('正在准备数据...\n');

if ~isfile(GIS_File), error('缺少 GIS 文件'); end
data_road = readtable(GIS_File);
x = data_road.x; y = data_road.y; z = data_road.z;

% 读取新的固定点文件
if ~isfile(Fixed_Point_File), error('缺少文件: %s (请先运行投影脚本生成)', Fixed_Point_File); end
data_fixed = readtable(Fixed_Point_File);
Pts_Fixed = [data_fixed.x, data_fixed.y, data_fixed.z];
Type_Fixed = ones(size(Pts_Fixed,1), 1) * 1; % 标记：1 = 固定点 (高优先级)

% --- 生成补充点 (保持原算法逻辑) ---
x_min = min(x); x_max = max(x);
x_edges = linspace(x_min, x_max, Num_Subsections + 1);
Pts_Supp = [];
[x_s, sort_idx] = sort(x); y_s = y(sort_idx); z_s = z(sort_idx);

for k = 1:Num_Subsections
    idx = (x_s >= x_edges(k)) & (x_s < x_edges(k+1));
    if ~any(idx), continue; end
    px = x_s(idx); py = y_s(idx); pz = z_s(idx);
    center = [mean(px), mean(py)];
    
    % 上半区最远点
    idx_up = py > center(2);
    if any(idx_up)
        d = sqrt((px(idx_up)-center(1)).^2 + (py(idx_up)-center(2)).^2);
        [~, mid] = max(d);
        tmp_idx = find(idx_up); real_id = tmp_idx(mid);
        Pts_Supp = [Pts_Supp; px(real_id), py(real_id), pz(real_id)];
    end
    % 下半区最远点
    idx_down = py <= center(2);
    if any(idx_down)
        d = sqrt((px(idx_down)-center(1)).^2 + (py(idx_down)-center(2)).^2);
        [~, mid] = max(d);
        tmp_idx = find(idx_down); real_id = tmp_idx(mid);
        Pts_Supp = [Pts_Supp; px(real_id), py(real_id), pz(real_id)];
    end
end
Type_Supp = ones(size(Pts_Supp,1), 1) * 2; % 标记：2 = 补充点 (低优先级)

fprintf('原始数据加载完成：固定点 %d 个，补充点 %d 个。\n', size(Pts_Fixed,1), size(Pts_Supp,1));

%% ========================================================================
%  Step 2: 路径合并与优化 (核心修改：优先级逻辑)
% ========================================================================
All_Pts = [Pts_Fixed; Pts_Supp];
All_Types = [Type_Fixed; Type_Supp];

% 按 X 坐标排序 (模拟沿公路飞行)
[~, sort_order] = sort(All_Pts(:,1));
All_Pts = All_Pts(sort_order, :);
All_Types = All_Types(sort_order);

% 计算动态阈值
diffs = diff(All_Pts(:,1:2));
dists = sqrt(sum(diffs.^2, 2));
Avg_Dist = mean(dists);
Limit_Dist = Avg_Dist * Threshold_Coeff;

fprintf('--- 优化参数 ---\n');
fprintf('平均间距: %.2f 米\n', Avg_Dist);
fprintf('合并阈值: %.2f 米\n', Limit_Dist);

Final_Path = [];
Discarded_Points = [];
Conflict_Pairs = [];

i = 1;
while i <= size(All_Pts, 1)
    Current_P = All_Pts(i, :);
    Current_Type = All_Types(i); % 1=Fixed, 2=Supp
    
    % 处理最后一个点
    if i == size(All_Pts, 1)
        Final_Path = [Final_Path; Current_P, Current_Type];
        break;
    end
    
    Next_P = All_Pts(i+1, :);
    Next_Type = All_Types(i+1);
    
    dist_next = sqrt((Current_P(1)-Next_P(1))^2 + (Current_P(2)-Next_P(2))^2);
    
    if dist_next < Limit_Dist
        % 发现距离过近，触发冲突处理
        Conflict_Pairs = [Conflict_Pairs; Current_P(1:2), Next_P(1:2)];
        
        % [核心逻辑修改] 基于类型的优先级判断
        if Current_Type == 1 && Next_Type == 2
            % 情况 A: 固定点(前) vs 补充点(后) -> 保留固定点，剔除补充点
            Final_Path = [Final_Path; Current_P, Current_Type];
            Discarded_Points = [Discarded_Points; Next_P];
            i = i + 2; % 跳过 Next_P
            
        elseif Current_Type == 2 && Next_Type == 1
            % 情况 B: 补充点(前) vs 固定点(后) -> 剔除补充点，保留固定点(下轮处理)
            Discarded_Points = [Discarded_Points; Current_P];
            i = i + 1; % 移动到 Next_P，它将在下一轮循环作为 Current_P 被保留
            
        elseif Current_Type == 1 && Next_Type == 1
            % 情况 C: 固定点 vs 固定点 -> 强制全部保留 (符合"保留固定点"需求)
            Final_Path = [Final_Path; Current_P, Current_Type];
            i = i + 1; 
            
        else 
            % 情况 D: 补充点 vs 补充点 -> 使用原有"择优"逻辑
            % 比较谁离再下一个目标更顺路
            if i+2 <= size(All_Pts, 1)
                Target_P = All_Pts(i+2, :);
            else
                Target_P = Current_P; 
            end
            
            d1 = norm(Current_P(1:3) - Target_P(1:3));
            d2 = norm(Next_P(1:3) - Target_P(1:3));
            
            if d1 < d2
                Final_Path = [Final_Path; Current_P, Current_Type];
                Discarded_Points = [Discarded_Points; Next_P];
                i = i + 2; 
            else
                Discarded_Points = [Discarded_Points; Current_P];
                i = i + 1; 
            end
        end
    else
        % 无冲突，保留当前点
        Final_Path = [Final_Path; Current_P, Current_Type];
        i = i + 1;
    end
end

fprintf('优化完成。保留点数: %d，剔除点数: %d。\n', size(Final_Path,1), size(Discarded_Points,1));

% 保存结果
T_out = table(Final_Path(:,1), Final_Path(:,2), Final_Path(:,3), Final_Path(:,4), ...
    'VariableNames', {'x', 'y', 'z', 'type_1fixed_2supp'});
writetable(T_out, Output_File);
fprintf('最终优化路径已保存至: %s\n', Output_File);

%% ========================================================================
%  Step 3: 绘图展示 (逻辑可视化版)
% ========================================================================
fprintf('正在绘制逻辑演示图...\n');
figure('Name', 'Path Optimization Logic', 'Color', 'w', 'Position', [50, 50, 1200, 700]);
hold on; grid on;

% 自动设置显示范围
if ~isempty(Discarded_Points)
    focus_x = Discarded_Points(1, 1);
    display_range = 2000; 
    xlim([focus_x - display_range, focus_x + display_range]);
else
    mid_x = mean(x);
    xlim([mid_x - 2000, mid_x + 2000]);
end
xl = xlim;

% Y轴自适应
idx_view = (x >= xl(1)) & (x <= xl(2));
if any(idx_view)
    yl_min = min(y(idx_view)); yl_max = max(y(idx_view));
    ylim([yl_min - 80, yl_max + 80]); 
end

% 1. 背景点
scatter(x(idx_view), y(idx_view), 15, [0.6 0.8 0.6], '.', 'HandleVisibility', 'off');

% 2. 原始点展示
% 固定点 (黑色方框)
idx_fix = (Pts_Fixed(:,1) >= xl(1)) & (Pts_Fixed(:,1) <= xl(2));
if any(idx_fix)
    scatter(Pts_Fixed(idx_fix,1), Pts_Fixed(idx_fix,2), 80, 'k', 's', 'LineWidth', 1.5, 'DisplayName', 'Fixed (Protected)');
end

% 补充点 (红色空心圆)
idx_supp = (Pts_Supp(:,1) >= xl(1)) & (Pts_Supp(:,1) <= xl(2));
if any(idx_supp)
    scatter(Pts_Supp(idx_supp,1), Pts_Supp(idx_supp,2), 80, 'r', 'o', 'LineWidth', 1.5, 'DisplayName', 'Supp (Candidate)');
end

% 3. 冲突连线 (黄色)
if ~isempty(Conflict_Pairs)
    for k = 1:size(Conflict_Pairs, 1)
        cp = Conflict_Pairs(k, :);
        if cp(1) >= xl(1) && cp(1) <= xl(2)
            line([cp(1), cp(3)], [cp(2), cp(4)], 'Color', [1 0.8 0], 'LineWidth', 3, 'HandleVisibility', 'off');
        end
    end
end

% 4. 被剔除的点 (灰色叉号)
if ~isempty(Discarded_Points)
    idx_dis = (Discarded_Points(:,1) >= xl(1)) & (Discarded_Points(:,1) <= xl(2));
    if any(idx_dis)
        scatter(Discarded_Points(idx_dis,1), Discarded_Points(idx_dis,2), 120, [0.5 0.5 0.5], 'x', ...
            'LineWidth', 2.5, 'DisplayName', 'Discarded (Redundant)');
    end
end

% 5. 最终路径 (红线) 和 选中点 (蓝色实心)
idx_path = (Final_Path(:,1) >= xl(1)) & (Final_Path(:,1) <= xl(2));
Path_View = Final_Path(idx_path, :);

if ~isempty(Path_View)
    plot(Final_Path(:,1), Final_Path(:,2), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Optimized Path');
    scatter(Path_View(:,1), Path_View(:,2), 60, 'b', 'filled', 'o', 'DisplayName', 'Selected Point');
end

title('Path Optimization: Fixed Points Retention & Supp Filtering');
xlabel('Longitude'); ylabel('Latitude');
legend('Location', 'bestoutside');

fprintf('绘图完成。\n');