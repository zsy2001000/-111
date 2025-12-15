function [T_total, Log_Details] = calculate_inspection_time_v2(P_uav, P_org, Point_Type, Custom_Params)
%% calculate_inspection_time_v2 - 基于视觉-动作协同的高精度巡检时间计算
%
% 说明：
%   该函数负责计算单个巡检点的毫秒级滞空时间。
%   巡检半径 (Radius) 直接在下方 Params 结构体中定义。
%
% 输入：
%   P_uav      : [1x3] 无人机坐标 (x, y, z)
%   P_org      : [1x3] 原始故障点坐标 (仅 Type 1 需要，否则传 [])
%   Point_Type : 1=固定点(精查+普查), 2=补充点(仅普查)
%
% 输出：
%   T_total    : 该点总停留时间 (秒)
%

    %% 1. [关键] 在此处定义巡检半径与硬件参数
    % =====================================================================
    Params = struct();
    
    % >>>>> 用户可在此修改半径 <<<<<
    Params.Radius_Scan    = 15.0;   % 区域覆盖半径 (米)
    % >>>>>>>>>>>>>>>>>>>>>>>>>>>>>

    % --- 相机与云台参数 ---
    Params.Sensor_W_mm    = 6.4;    % 传感器宽度
    Params.Image_W_px     = 4000;   % 像素宽度
    Params.F_min_mm       = 4.5;    % 广角焦距
    Params.F_max_mm       = 135.0;  % 长焦焦距
    Params.Zoom_Speed     = 30.0;   % 变焦速度 (mm/s)
    Params.Gimbal_Speed   = 45.0;   % 云台转速 (deg/s)
    
    % --- 动作耗时参数 ---
    Params.Stab_Time_Long = 1.5;    % 长焦稳定时间
    Params.Stab_Time_Short= 0.5;    % 广角稳定时间
    Params.Time_AF        = 0.5;    % 对焦
    Params.Time_Shutter   = 0.1;    % 曝光
    Params.Time_Interval  = 0.5;    % 间隔
    Params.Overlap_Ratio  = 0.3;    % 拼图重叠率
    Params.Time_Brake     = 3.0;    % 进场刹车时间
    
    % --- 清晰度要求 (GSD) ---
    Params.GSD_Fine       = 0.0005; % 精查 (0.5 mm/px)
    Params.GSD_Area       = 0.0020; % 普查 (2.0 mm/px)
    
    % 覆盖默认参数
    if nargin >= 4 && ~isempty(Custom_Params)
        fnames = fieldnames(Custom_Params);
        for i = 1:length(fnames)
            Params.(fnames{i}) = Custom_Params.(fnames{i});
        end
    end
    Pixel_Size_mm = Params.Sensor_W_mm / Params.Image_W_px;

    %% 2. 计算逻辑
    % =====================================================================
    % 初始化状态
    Current_F_mm = Params.F_min_mm; 
    Current_Pitch = -90; 
    T_total = 0;
    
    % 阶段 0: 进场
    T_init = Params.Time_Brake;
    T_total = T_total + T_init;
    
    % 阶段 1: 固定点精查 (仅 Type 1)
    T_phase1 = 0;
    if Point_Type == 1 && ~isempty(P_org)
        % 几何解算
        Vec_View = P_org - P_uav; 
        Dist_Slant = norm(Vec_View); 
        Dist_Horiz = norm(Vec_View(1:2));
        Height_Diff = Vec_View(3); 
        Target_Pitch = rad2deg(atan2(Height_Diff, Dist_Horiz)); 
        
        % 光学解算
        Req_F_mm = (Dist_Slant * 1000 * Pixel_Size_mm) / (Params.GSD_Fine * 1000); 
        Target_F_mm = min(max(Req_F_mm, Params.F_min_mm), Params.F_max_mm);
        
        % 动作时间
        t_zoom = abs(Target_F_mm - Current_F_mm) / Params.Zoom_Speed;
        t_gimbal = abs(Target_Pitch - Current_Pitch) / Params.Gimbal_Speed;
        
        T_phase1 = max(t_zoom, t_gimbal) + Params.Stab_Time_Long + Params.Time_AF + Params.Time_Shutter;
        T_total = T_total + T_phase1;
        
        Current_F_mm = Target_F_mm;
        Current_Pitch = Target_Pitch;
    end
    
    % 阶段 2: 区域普查 (通用)
    T_trans = 0; T_phase2 = 0;
    
    % 切换/准备
    Height_Rel = max(P_uav(3), 30); % 防止高度过低
    Req_F_Area = (Height_Rel * 1000 * Pixel_Size_mm) / (Params.GSD_Area * 1000);
    Target_F_Area = min(max(Req_F_Area, Params.F_min_mm), Params.F_max_mm);
    
    t_zoom_back = abs(Target_F_Area - Current_F_mm) / Params.Zoom_Speed;
    t_gimbal_back = abs(-90 - Current_Pitch) / Params.Gimbal_Speed;
    
    T_trans = max(t_zoom_back, t_gimbal_back);
    T_total = T_total + T_trans;
    Current_F_mm = Target_F_Area;
    
    % 拼图扫描
    Lx_m = (Params.Sensor_W_mm * Height_Rel) / Current_F_mm;
    Ly_m = (Params.Sensor_W_mm * 0.75 * Height_Rel) / Current_F_mm;
    
    Num_Cols = ceil((2 * Params.Radius_Scan) / (Lx_m * (1 - Params.Overlap_Ratio)));
    Num_Rows = ceil((2 * Params.Radius_Scan) / (Ly_m * (1 - Params.Overlap_Ratio)));
    Num_Photos = Num_Cols * Num_Rows;
    
    T_phase2 = Num_Photos * (0.5 + Params.Stab_Time_Short + Params.Time_Shutter + Params.Time_Interval);
    T_total = T_total + T_phase2;
    
    %% 日志
    Log_Details.Type = Point_Type;
    Log_Details.T_init = T_init;
    Log_Details.T_fix_inspect = T_phase1;
    Log_Details.T_area_scan = T_phase2;
end