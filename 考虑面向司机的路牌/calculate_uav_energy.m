function [E_total, E_hover, E_flight, E_climb, T_total] = calculate_uav_energy(path_points, time_placeholder, weight_input)
%% calculate_uav_energy - 物理引擎 (主程序兼容版)
%
% 功能：
%   计算无人机能耗。
%   [特殊适配] 为了兼容 run_paper_reproduction_figs.m 等主程序，
%   本函数保留了 3 个输入参数的格式，但在内部自动忽略第 2 个参数。
%
% 输入：
%   path_points      : [N x D] 矩阵
%   time_placeholder : [被忽略] 以前是 hover_time，现在不使用，由内部视觉算法接管。
%   weight_input     : (可选) 无人机重量 (N)，默认 30N。
%

    %% 1. 物理参数
    % -----------------------------------------------------------
    % 兼容性处理：如果只传了 2 个参数 (新写法)，则 weight 是第 2 个
    if nargin < 3 || isempty(weight_input)
        if nargin == 2 && isscalar(time_placeholder) && time_placeholder < 100 
            % 这种情况下，可能是新接口误传了 calculate_uav_energy(path, weight)
            % 但通常主程序传的是 (path, 40, 25)，所以这里按标准 3 参数处理
            W = 30;
        else
            W = 30;
        end
        % 如果第3个参数真的存在
        if nargin == 3 && ~isempty(weight_input)
            W = weight_input;
        end
    else
        W = weight_input;
    end

    rho = 1.225; A = 0.79; sigma = 0.05; Cd0 = 0.012; d0 = 0.6; kappa = 1.1; U_tip = 48;
    V_avg = 10; 
    
    v_h = sqrt(W / (2 * rho * A));
    P_i_hover = kappa * W * v_h;
    P_p_hover = (sigma * Cd0 / 8) * rho * A * (U_tip^3);
    P_hover_total = P_i_hover + P_p_hover;
    
    %% 2. 初始化
    E_total = 0; E_hover = 0; E_flight = 0; E_climb = 0; T_total = 0;
    Num_Pts = size(path_points, 1);
    if Num_Pts == 0, return; end
    Cols = size(path_points, 2);
    
    %% 3. 悬停/巡检能耗 (使用新版时间函数，忽略 time_placeholder)
    % -----------------------------------------------------------
    for i = 1:Num_Pts
        P_curr = path_points(i, 1:3);
        
        if P_curr(3) < 1.0
            t_inspection = 0; % 起飞/地面点不计算巡检时间
        else
            % A. 解析类型 (兼容 3列 简单路径)
            if Cols >= 4
                p_type = path_points(i, 4);
            else
                p_type = 2; % 默认为补充点 (Type 2)，仅做区域扫描
            end
            
            % B. 解析原始坐标 (用于 Type 1 精查)
            if Cols >= 7
                P_org = path_points(i, 5:7);
            else
                P_org = []; 
            end
            
            % C. 调用时间计算 (无需传入半径，内部已定义)
            [t_inspection, ~] = calculate_inspection_time_v2(P_curr, P_org, p_type, []);
        end
        
        e_h = P_hover_total * t_inspection;
        E_hover = E_hover + e_h;
        T_total = T_total + t_inspection;
    end
    
    %% 4. 飞行能耗 (保持不变)
    % -----------------------------------------------------------
    for i = 1:Num_Pts-1
        P1 = path_points(i, 1:3); P2 = path_points(i+1, 1:3);
        dist_3d = norm(P2 - P1); dist_z = P2(3) - P1(3);
        
        if dist_3d < 1e-3, continue; end
        
        dt = dist_3d / V_avg; 
        
        P_para = 0.5 * d0 * rho * V_avg^3; 
        P_i_fwd = P_i_hover * (v_h / V_avg); 
        mu = V_avg / U_tip; 
        P_p_fwd = P_p_hover * (1 + 4.65 * mu^2);
        P_level_fly = P_para + P_i_fwd + P_p_fwd;
        
        v_z = dist_z / dt;
        if dist_z > 0
            P_segment = P_level_fly + W * v_z;
            E_climb = E_climb + (W * v_z * dt);
        else
            P_segment = max(P_level_fly + (W * v_z * 0.5), P_p_hover); 
        end
        
        E_flight = E_flight + (P_level_fly * dt); 
        E_total = E_total + (P_segment * dt);
        T_total = T_total + dt;
    end
    
    E_total = E_total + E_hover;
end