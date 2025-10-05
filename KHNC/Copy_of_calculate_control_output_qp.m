function [control_output, s] = calculate_control_output_qp(stack_p, stack_q, stack_F, stack_G, target_positions, etar, stack_tao_0, stack_v0_hat, d_v0_hat, index)
% 单体控制的 CLF-CBF-QP 控制器
% 目标：到达目标点，同时躲避动态障碍物 和 其他无人艇

global max_tao max_heading;
global R_c R_sen dynamic_obstacles; 

% --- 控制器可调参数 ---
H = diag([0.5, 1.5]); 
k_p = 1.0;          
gamma_clf = 5.0;    
gamma_cbf1 = 2.0;   
gamma_cbf2 = 1.0;   
activation_distance = R_sen; 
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

% === 1. QP 目标函数 ===
H_qp = 2 * H;
f_qp = zeros(2,1);

% === 2. CLF 性能约束 ===
p_e = p_i - p_d;
s = q_i + k_p * p_e;
V = 0.5 * (s.' * s);
A_ineq_clf = s.' * G_i;
b_ineq_clf = -s.' * F_i - s.' * (k_p * q_i) - gamma_clf * V;

% === 3. CBF 安全约束列表初始化 ===
A_ineq_cbf_list = [];
b_ineq_cbf_list = [];

% --- 3a. CBF 约束: 躲避动态障碍物 ---
for j = 1:numel(dynamic_obstacles)
    p_o = dynamic_obstacles{j}(1:2);
    v_o = dynamic_obstacles{j}(3:4);
    R_o = dynamic_obstacles{j}(5);
    dist_io = norm(p_i - p_o);

    if dist_io < activation_distance
        % --- 这里是第一个修改点 ---
        D_safe = R_o; % 按您的要求，安全距离仅为障碍物半径
        
        p_io = p_i - p_o;
        q_io = q_i - v_o;

        h = dist_io^2 - D_safe^2;
        h_dot = 2 * p_io.' * q_io;
        
        Lf_h_dot = 2 * (q_io.' * q_io) + 2 * (p_io.' * F_i);
        Lg_h_dot = 2 * p_io.' * G_i;
        
        A_ineq_cbf = -Lg_h_dot;
        b_ineq_cbf = Lf_h_dot + gamma_cbf1 * h_dot + gamma_cbf2 * h;
        
        A_ineq_cbf_list = [A_ineq_cbf_list; A_ineq_cbf];
        b_ineq_cbf_list = [b_ineq_cbf_list; b_ineq_cbf];
    end
end

% --- 3b. CBF 约束: 无人艇间避碰 ---
for j = 1:N
    if index == j
        continue; 
    end

    p_j = stack_p{j}(1:2);
    q_j = stack_q{j};
    if isrow(q_j), q_j = q_j.'; end
    dist_ij = norm(p_i - p_j);

    if dist_ij < activation_distance
        % --- 这里是第二个修改点 ---
        D_safe = R_c; % 按您的要求，安全距离仅为对方无人艇半径
        
        p_ij = p_i - p_j;
        q_ij = q_i - q_j;

        h = dist_ij^2 - D_safe^2;
        h_dot = 2 * p_ij.' * q_ij;

        F_j = stack_F{j}; 
        
        Lf_h_dot = 2 * (q_ij.' * q_ij) + 2 * (p_ij.' * (F_i - F_j));
        Lg_h_dot = 2 * p_ij.' * G_i;
        
        A_ineq_cbf = -Lg_h_dot;
        b_ineq_cbf = Lf_h_dot + gamma_cbf1 * h_dot + gamma_cbf2 * h;
        
        A_ineq_cbf_list = [A_ineq_cbf_list; A_ineq_cbf];
        b_ineq_cbf_list = [b_ineq_cbf_list; b_ineq_cbf];
    end
end

% === 4. 合并所有约束并求解 ===
A_ineq = [A_ineq_clf; A_ineq_cbf_list];
b_ineq = [b_ineq_clf; b_ineq_cbf_list];

lb = -Inf(2,1);
ub =  Inf(2,1);

persistent qp_opts
if isempty(qp_opts)
    qp_opts = optimoptions('quadprog','Display','off');
end

[control_output, ~, exitflag] = quadprog(H_qp, f_qp, A_ineq_clf, b_ineq_clf, [], [], lb, ub, [], qp_opts);

if exitflag < 1
    fprintf('QP warning: index %d, total constraints=%d, exitflag=%d\n', index, size(A_ineq,1), exitflag);
    control_output = tao_prev;
end

% === 5. 控制饱和 ===
control_output = sat(control_output, max_tao, -max_tao, max_heading, -max_heading);
end