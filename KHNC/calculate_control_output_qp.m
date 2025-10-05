function [control_output, s] = calculate_control_output_qp(stack_p, stack_q, stack_F, stack_G, target_positions, etar, stack_tao_0, stack_v0_hat, d_v0_hat, index)
% 混合控制器: CLF(含势场) + CBF(仅障碍物) + 任务完成检查

global max_tao max_heading;
global R_c R_sen dynamic_obstacles; 

% --- 控制器可调参数 ---
H = diag([0.8, 1.2]); 
k_p = 5.0;          
gamma_clf = 5.0;    
pf_gain = 1.5;
pf_distance_of_influence = R_sen;
gamma_cbf1 = 1;
gamma_cbf2 = 5;
activation_distance = R_sen;

% 新增: 任务完成检查的容忍度参数
goal_tolerance = 1.5;   % 距离目标的容忍半径 (米)
speed_tolerance = 1;  % 速度容忍值 (米/秒)
% ---------------------

% === 读取当前状态和模型 ===
p_i = stack_p{index}(1:2);
q_i = stack_q{index};
F_i = stack_F{index};
G_i = stack_G{index};
p_d = target_positions{index}(1:2);
tao_prev = stack_tao_0{index};
N = numel(stack_p); 

if isrow(q_i), q_i = q_i.'; end
if isrow(tao_prev), tao_prev = tao_prev.'; end

% ==========================================================
% ============= 新增：任务完成检查 =========================
% ==========================================================
p_e = p_i - p_d; % 计算位置误差
if norm(p_e) < goal_tolerance
    % 如果已经到达目标点并停下，则直接输出零控制，跳过QP计算
    control_output = [0; 0];
    s = [0; 0];
    return; % 提前退出函数
end
% ==========================================================
% ======================= 检查结束 =========================
% ==========================================================

% === 1. QP 目标函数 ===
H_qp = 2 * H;
f_qp = zeros(2,1);

% === 2. 计算无人艇间斥力势场 ===
V_rep_grad = zeros(2,1);
for j = 1:N
    if index == j, continue; end
    
    p_j = stack_p{j}(1:2);
    p_ij = p_i - p_j;
    dist_ij = norm(p_ij);
    
    if dist_ij < pf_distance_of_influence
        if dist_ij > R_c
            force_magnitude = pf_gain * (dist_ij + R_c -2*R_sen)/(dist_ij *(dist_ij - R_c)^3);
            force_vector = force_magnitude * p_ij;
            V_rep_grad = V_rep_grad + force_vector;
        end
    end
end

% === 3. CLF 性能约束 (已整合斥力势场) ===
s = q_i + k_p * p_e;
V = 0.5 * (s.' * s);

A_ineq_clf = s.' * G_i;
b_ineq_clf = -s.' * F_i - s.' * (k_p * q_i) - gamma_clf * V - s.' * V_rep_grad;

% === 4. CBF 安全约束 (仅用于障碍物) ===
A_ineq_cbf_list = [];
b_ineq_cbf_list = [];
for j = 1:numel(dynamic_obstacles)
    p_o = dynamic_obstacles{j}(1:2);
    v_o = dynamic_obstacles{j}(3:4);
    R_o = dynamic_obstacles{j}(5);
    p_io = p_i - p_o;
    dist_io_sq = p_io.' * p_io;

    if dist_io_sq < activation_distance^2
        D_safe = R_o; 
        q_io = q_i - v_o;

        h = dist_io_sq - D_safe^2;
        h_dot = 2 * p_io.' * q_io;
        
        Lf_h_dot = 2 * (q_io.' * q_io) + 2 * (p_io.' * F_i);
        Lg_h_dot = 2 * p_io.' * G_i;
        
        A_ineq_cbf = -Lg_h_dot;
        b_ineq_cbf = Lf_h_dot + gamma_cbf1 * h_dot + gamma_cbf2 * h;
        
        A_ineq_cbf_list = [A_ineq_cbf_list; A_ineq_cbf];
        b_ineq_cbf_list = [b_ineq_cbf_list; b_ineq_cbf];
    end
end

% === 5. 合并所有约束并求解 ===
A_ineq = [A_ineq_clf; A_ineq_cbf_list];
b_ineq = [b_ineq_clf; b_ineq_cbf_list];
lb = [-Inf; -Inf];
ub = [Inf; Inf];

persistent qp_opts
if isempty(qp_opts)
    qp_opts = optimoptions('quadprog','Display','off');
end

[control_output, ~, exitflag] = quadprog(H_qp, f_qp, A_ineq, b_ineq, [], [], lb, ub, [], qp_opts);

if exitflag < 1
    fprintf('QP warning: index %d, total constraints=%d, exitflag=%d\n', index, size(A_ineq,1), exitflag);
    control_output = tao_prev;
end

% === 6. 控制饱和 ===
control_output = sat(control_output, max_tao, -max_tao, max_heading, -max_heading);
end