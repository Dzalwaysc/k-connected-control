function [d_v0_hat,v0_hat] = calculate_leader_vene_hat(stack_p, stack_q, A, b, etar, detar, stack_v0_hat, dt, index)
global k_beta l;% 控制参数
global R_sen R_c k; % 最大通信半径 连通度k
N = numel(stack_p);
ah = [0;0];
dV_p = [0;0];
d_ij = 40;



v0_hat =  etar{index}(1:2) - stack_p{index}(1:2);
d_v0_hat = -stack_q{index};
u_max = 50;
r_max = 20;
v0_hat = sat(v0_hat,u_max,-u_max, r_max, -r_max);


% d_v0_hat =  2*(etar{index}(1:2) - stack_p{index}(1:2)) -2*(stack_q{index});
% v0_hat = stack_v0_hat{index} + d_v0_hat*dt;
% u_max = 50;
% r_max = 20;
% v0_hat = sat(v0_hat,u_max,-u_max, r_max, -r_max);