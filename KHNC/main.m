hold off
clc
clear all
close all
%% ==================== 1. 修改：重命名总时长变量 ========================
t_max = 70; % 原来的 t, 现在表示最大仿真时长
num = 100*t_max; 
dt = t_max/num;
% ========================================================================
rec_loop = 0;
%% 无人艇位置生成
N = 10; dis_min = 5;  dis_max = 200; 
x_range = [-300, 0]; y_range = [0, 500];
%% 拓扑图
Adj_matrix = zeros(N);
b_leader = zeros(N,1);
b_leader(:,1) = 1;
b_leader(N,1) = 1;
%% 通信半径 算法连通度需求
global R_sen R_c k; 
R_sen = 50; R_c = 10; k = 2;
%% 算法参数
global k_beta; k_beta = 2;
global max_tao max_heading l s_max s_r ;
l = 2.5;
max_tao = 150; max_heading = 150; s_max = 15; s_r = 15;
%% 障碍物信息
global obstacle; 
obstacle{1} = [220;120;0.05;0;20];
obstacle{2} = [80;230;0.05;0;25];
obstacle{3} = [260;220;0.05;0;30];
global dynamic_obstacles;
dynamic_obstacles{1} =   [220;120;0.05;0;20];
dynamic_obstacles{2} = [80;230;0.05;0;25];
dynamic_obstacles{3} = [260;220;0.05;0;30];
%% 仿真结束的判定标准
goal_tolerance = 1.5;
speed_tolerance = 0.3;
%% 初始化无人艇位置
[stack_eta, stack_v] = Initialize_USV_positions(N, dis_min, dis_max, x_range, y_range);
calculate_if_k_connected(stack_eta, k, R_sen); 
%% 初始化领导者位置
etar = [-50; 0; 00*pi/180];
%% 初始位置
stack_eta{1} = [299; 245; pi/3]; 
stack_eta{2} = [148; 201; -pi/2]; 
stack_eta{3} = [23; 211; pi/2]; 
stack_eta{4} = [300; 71; pi/2]; 
stack_eta{5} = [289; 276; pi/2]; 
stack_eta{6} = [54; 140; pi/3]; 
stack_eta{7} = [24; 297; -pi/2]; 
stack_eta{8} = [263; 119; pi/2]; 
stack_eta{9} = [50; 88; pi/2]; 
stack_eta{10} = [278; 92; pi/2];
%% 构筑k连通期望构型
[target_positions, ~, ~, hierarchy, ~, ~] = establish_k_connectivity_fast(stack_eta, R_sen, k);
Adj_matrix = calculate_communication_matrix(stack_eta, Adj_matrix, R_sen, R_c);
%% 初始化变量
stack_tao = cell(1,N);
stack_tao_0 = cell(1,N);
stack_v0_hat = cell(1,N); d_v0_hat = cell(1,N); 
stack_p = cell(1,N); stack_q = cell(1,N);
stack_F = cell(1,N); stack_G = cell(1,N);
stack_s = cell(1,N);
for index=1:N
    stack_tao_0{index} = [0; 0];
    stack_v0_hat{index} = [0; 0];
end
%% 要记录的变量
store_tao = cell(1,N);
store_virtual_vene = cell(1,N);
store_s = cell(1,N);
follower = cell(1,N); 
tar_yaw = cell(1,N); 
A_history = cell(1, num);
tar_path = zeros(num+1, 3);
tar_path(1,:) = etar;
Time = zeros(1, num);
for i = 1:N
    follower{i} = zeros(num+1, 3);
    follower{i}(1,:) = stack_eta{i};
    tar_yaw{i} = zeros(num+1, 1);
    store_tao{i} = zeros(num, 2);
    store_virtual_vene{i} = zeros(num, 2);
    store_s{i} = zeros(num, 2);
end

%% 积分
loop = 1;
while loop <= num
    
    for index = 1:N
        [stack_p{index}, stack_q{index}, stack_F{index}, stack_G{index}] = calculate_underactuated_model(stack_eta, stack_v, l, index);
        composite_p{index} = [stack_p{index};hierarchy(index)];
    end
    
    %% ================= 2. 修改：将当前时间变量命名为 t =======================
    t = loop*dt; % t 现在是当前循环的实时时间
    % =========================================================================
    
    [~, detar] = trajectory(t, etar); % trajectory 函数现在接收正确的实时时间 t
    etar = etar + detar*dt;
    
    for n = 1:numel(dynamic_obstacles)
        dynamic_obstacles{n}(1:2) = dynamic_obstacles{n}(1:2) + dynamic_obstacles{n}(3:4) * dt;
    end
    
    Adj_matrix = calculate_communication_matrix(stack_p, Adj_matrix, R_sen, R_c);
    
    %% 计算期望速度 QP计算控制输出 积分计算当前速度位置
    for index = 1:N
        [d_v0_hat{index},stack_v0_hat{index}] = calculate_leader_vene_hat(stack_p, stack_q, Adj_matrix, b_leader, target_positions, detar, stack_v0_hat, dt, index);
        [stack_tao{index},stack_s{index}] = calculate_control_output_qp(stack_p, stack_q,stack_F,stack_G,target_positions, etar, stack_tao_0, stack_v0_hat,d_v0_hat, index);
        stack_tao_0{index} = stack_tao{index}';
        [stack_deta, stack_dv] = usv_plant(stack_eta, stack_v, stack_tao, stack_v0_hat, index);
        stack_eta{index} = stack_eta{index} + stack_deta*dt;
        stack_v{index} = stack_v{index} + stack_dv*dt;
    end
    
    %% 记录信息
    for i = 1:N
        follower{i}(loop+1,:) = stack_eta{i};
        tar_yaw{i}(loop+1,:) = atan2(stack_v0_hat{i}(2), stack_v0_hat{i}(1));
        store_tao{i}(loop,:) = stack_tao{i};
        store_virtual_vene{i}(loop,:)  = stack_v0_hat{i};
        store_s{i}(loop,:)  = stack_s{i};
    end
    tar_path(loop+1,:) = etar;
    A_history{loop} = Adj_matrix;
    Time(loop) = t;
    
    if ((loop - rec_loop) * dt > 0.5 )
        plot_movie_real; % 调用绘图函数时，它会找到正确的实时变量 t
        rec_loop = loop;
    end
    
    %% 结束条件判断
    all_usvs_reached = true;
    for index = 1:N
        p_e = stack_p{index} - target_positions{index}(1:2);
        if (norm(p_e) > goal_tolerance) || (norm(stack_q{index}) > speed_tolerance)
            all_usvs_reached = false;
            break;
        end
    end
    
    if all_usvs_reached
        %% ============ 3. 修改：更新结束提示信息中的时间变量 ==============
        fprintf('All USVs have reached their target positions at loop %d (t=%.2f s). Simulation ending.\n', loop, t);
        % =========================================================================
        break; 
    end
    
    loop = loop + 1;
end

%% 裁剪未使用的记录数据
final_loop_count = loop;
for i = 1:N
    follower{i} = follower{i}(1:final_loop_count+1, :);
    tar_yaw{i} = tar_yaw{i}(1:final_loop_count+1, :);
    store_tao{i} = store_tao{i}(1:final_loop_count, :);
    store_virtual_vene{i} = store_virtual_vene{i}(1:final_loop_count, :);
    store_s{i} = store_s{i}(1:final_loop_count, :);
end
tar_path = tar_path(1:final_loop_count+1, :);
A_history = A_history(1:final_loop_count);
Time = Time(1:final_loop_count);

hold off;
close all;
plot_mian;