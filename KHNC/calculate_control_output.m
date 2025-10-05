function [control_output, s] = calculate_control_output(stack_p, stack_q,stack_F,stack_G,target_positions, etar, stack_tao_0, stack_v0_hat,d_v0_hat, index)
global max_tao max_heading l s_max s_r dynamic_obstacles;
global R_sen R_c k k_beta;

p_i = stack_p{index}(1:2);  % 当前无人艇的位置信息
q_i = stack_q{index};  % 当前无人艇的速度信息

%% 滑膜
% 基础滑膜
k_beta = 3;
k2 = 2;
dV_p = 2*(stack_p{index} - target_positions{index}(1:2));
% dV_p = sat(dV_p,max_tao,-max_tao, max_heading, -max_heading);
eta_e = stack_p{index} - target_positions{index}(1:2);
s =  stack_q{index} + k_beta*eta_e;

%% 避障
v_avoid_alpha = [0;0];
dV_avoid = [0;0];

for j=1:numel(dynamic_obstacles)
    p_o = dynamic_obstacles{j}(1:2);
    v_o = dynamic_obstacles{j}(3:4);  % 障碍物速度
    R_dan = dynamic_obstacles{j}(5) +1;
    norm_pio = norm(p_i-p_o);
    p_io = p_i - p_o;
    q_io = q_i - v_o;
    if norm_pio <= 50
        miu = R_dan/norm_pio;
        alpha_k = (p_i - p_o)/norm_pio;
        P = eye(2) - alpha_k * alpha_k';
        p_j_hat = miu * p_i + eye(2)*(1-miu)*p_o;
        norm_pij = norm(p_i-p_j_hat);
        vene_j = P * q_i;
        % w_avoide = ((-2)/ (norm_pij * (norm_pij -R_dan)^3));
        w_avoide = ((-2)/ ((1+ norm_pij)^3));
        w_avoide = ((-2)/ (norm_pij * (1+ norm_pij)^3));
        w_ij = w_avoide;

    else
        w_ij = 0;
        vene_j = q_i;
    end

    dV_avoid = dV_avoid + w_ij * (p_i - p_o);
    v_avoid_alpha = v_avoid_alpha + w_ij * (stack_q{index}(1:2) - vene_j);
end


% 
% k1 = diag([5; 5]);
% k2 = diag([1; 0.5]);
% k_p = 1;


k1 = diag([5; 5]);
k2 = diag([1; 1]);
k_p = 1;

tao = inv(stack_G{index})*(-stack_F{index} - k_beta*stack_q{index} - 2*dV_p - k1*dV_avoid - k2* v_avoid_alpha  - 2*tanh(s));
tao = inv(stack_G{index})*(-stack_F{index} - k_beta*stack_q{index} - k_p*dV_p - k1*dV_avoid - k2* v_avoid_alpha);
control_output = tao;
control_output = sat(control_output,max_tao,-max_tao, max_heading, -max_heading);
% 
% 
% s = stack_q{index}-stack_v0_hat{index};
% % s =  stack_q{index} + k_beta*eta_e;
% % s = sat(s,s_max,-s_max,s_r, -s_r);
% tao = inv(stack_G{index})*(-stack_F{index} -d_v0_hat{index}- k_beta*s - tanh(s) - k1*dV_avoid - k2* v_avoid_alpha);
% 
% control_output = tao;
% control_output = sat(control_output,max_tao,-max_tao, max_heading, -max_heading);

end