function generate_fixed_points(gis_filename, output_filename, num_fixed_desired, force_regen)
%% 模块：生成固定巡检点 (混合分布 + 防重叠距离约束版)
% 
% 修改说明：
%   1. [防重叠] 新增距离约束逻辑。生成的点之间必须保持一定距离 (默认 15米)。
%      避免了巡检点重叠或过于密集的问题。
%   2. [混合分布] 保持 50% 边缘 + 50% 路面的混合采样策略。
%   3. [兜底机制] 如果高标准(15m)筛选后点数不足，会自动降低标准(2m)补齐，
%      确保最终生成的点数达标。
%
% 输入：
%   gis_filename: GIS 数据文件路径
%   output_filename: 输出 CSV 路径
%   num_fixed_desired: 目标生成的总点数
%   force_regen: (可选) true 表示强制重新生成

    % --- 0. 参数默认值处理 ---
    if nargin < 4
        force_regen = false;
    end

    % --- 1. 持久化检查 ---
    if isfile(output_filename) && ~force_regen
        fprintf('[模块提示] 固定点文件 (%s) 已存在，跳过生成步骤。\n', output_filename);
        return;
    end

    fprintf('[模块启动] 正在生成固定巡检点 (防重叠 + 混合分布)...\n');

    % --- 2. 读取 GIS 数据 ---
    if ~isfile(gis_filename)
        error('未找到 GIS 文件: %s', gis_filename);
    end
    data = readtable(gis_filename);
    x = data.x; y = data.y; z = data.z;

    % =====================================================================
    % 手动指定关键点 (优先保留)
    % =====================================================================
    Manual_Inputs = [
        3.54325e5, 2.94065e6;  % 左下
        3.54375e5, 2.94066e6;  % 下侧
        3.54470e5, 2.94090e6;  % 右上1
        3.54490e5, 2.94100e6;  % 右上2
        3.54420e5, 2.94073e6;  % 中间
    ];

    % --- 3. 构建候选池 ---
    [x_sorted, sort_idx] = sort(x);
    y_sorted = y(sort_idx);
    z_sorted = z(sort_idx);
    
    Edge_Pool = []; % 边缘候选点
    Road_Pool = []; % 路面候选点
    
    Fine_Sections = 300; 
    x_edges = linspace(min(x), max(x), Fine_Sections + 1);
    
    for k = 1:Fine_Sections
        idx = (x_sorted >= x_edges(k)) & (x_sorted < x_edges(k+1));
        if ~any(idx), continue; end
        
        sub_x = x_sorted(idx); sub_y = y_sorted(idx); sub_z = z_sorted(idx);
        cy = mean(sub_y);
        dists = sqrt((sub_x-mean(sub_x)).^2 + (sub_y-cy).^2);
        max_d = max(dists);
        if max_d < 1e-3, continue; end 
        
        % 分类：边缘(>90%) vs 路面(<90%)
        edge_mask = dists >= (max_d * 0.90);
        road_mask = dists < (max_d * 0.90);
        
        if any(edge_mask)
            Edge_Pool = [Edge_Pool; sub_x(edge_mask), sub_y(edge_mask), sub_z(edge_mask)];
        end
        if any(road_mask)
            Road_Pool = [Road_Pool; sub_x(road_mask), sub_y(road_mask), sub_z(road_mask)];
        end
    end
    
    % --- 4. 处理手动点 ---
    All_Candidates = [Edge_Pool; Road_Pool];
    Final_Fixed_Points = [];
    
    if ~isempty(Manual_Inputs)
        for i = 1:size(Manual_Inputs, 1)
            mx = Manual_Inputs(i, 1); my = Manual_Inputs(i, 2);
            dists = sqrt((All_Candidates(:,1) - mx).^2 + (All_Candidates(:,2) - my).^2);
            [~, min_idx] = min(dists);
            Final_Fixed_Points = [Final_Fixed_Points; All_Candidates(min_idx, :)];
        end
    end
    
    % --- 5. 混合随机补齐 (核心修改：带距离约束) ---
    Num_Existing = size(Final_Fixed_Points, 1);
    Num_To_Generate = num_fixed_desired - Num_Existing;
    
    % [配置] 最小安全距离 (单位：米)
    % 设为 15米，防止点太密。如果点不够，后面会自动降低标准。
    Safety_Dist = 15.0; 
    
    if Num_To_Generate > 0
        Num_Edge_Target = ceil(Num_To_Generate * 0.5);
        Num_Road_Target = Num_To_Generate - Num_Edge_Target;
        
        % 打乱候选池顺序 (实现随机性)
        if ~isempty(Edge_Pool)
            Edge_Pool = Edge_Pool(randperm(size(Edge_Pool,1)), :);
        end
        if ~isempty(Road_Pool)
            Road_Pool = Road_Pool(randperm(size(Road_Pool,1)), :);
        end
        
        % (A) 尝试添加边缘点 (高标准筛选)
        [Final_Fixed_Points, count_e] = append_points_safe(Final_Fixed_Points, Edge_Pool, Num_Edge_Target, Safety_Dist);
        
        % (B) 尝试添加路面点 (高标准筛选)
        [Final_Fixed_Points, count_r] = append_points_safe(Final_Fixed_Points, Road_Pool, Num_Road_Target, Safety_Dist);
        
        % (C) 兜底补齐：如果因为距离太远导致没加够，降低标准 (2米) 再加一次
        % 确保总数达标，同时防止完全重叠
        Current_Total = size(Final_Fixed_Points, 1);
        if Current_Total < num_fixed_desired
            Needed = num_fixed_desired - Current_Total;
            Fallback_Dist = 2.0; % 最低容忍距离
            
            % 混合剩余所有候选点
            Leftover_Pool = [Edge_Pool; Road_Pool]; 
            Leftover_Pool = Leftover_Pool(randperm(size(Leftover_Pool,1)), :);
            
            [Final_Fixed_Points, ~] = append_points_safe(Final_Fixed_Points, Leftover_Pool, Needed, Fallback_Dist);
        end
    end
    
    % 按经度排序
    [~, sort_fix] = sort(Final_Fixed_Points(:,1));
    Final_Fixed_Points = Final_Fixed_Points(sort_fix, :);
    
    % --- 6. 保存 ---
    T = table(Final_Fixed_Points(:,1), Final_Fixed_Points(:,2), Final_Fixed_Points(:,3), ...
              'VariableNames', {'x', 'y', 'z'});
    writetable(T, output_filename);
    
    fprintf('[模块完成] 固定点生成完毕 (已执行防重叠筛选)。\n');
    fprintf('           总计点数: %d 个\n', size(Final_Fixed_Points, 1));
end

%% 内部辅助函数：带距离约束的添加逻辑
function [current_pts, added_count] = append_points_safe(current_pts, candidate_pool, target_count, min_dist)
    added_count = 0;
    if isempty(candidate_pool), return; end
    
    for i = 1:size(candidate_pool, 1)
        if added_count >= target_count
            break;
        end
        
        candidate = candidate_pool(i, :);
        
        % 检查与【已有所有点】的距离
        if isempty(current_pts)
            is_safe = true;
        else
            dists = sqrt(sum((current_pts - candidate).^2, 2));
            is_safe = all(dists >= min_dist);
        end
        
        if is_safe
            current_pts = [current_pts; candidate];
            added_count = added_count + 1;
        end
    end
end