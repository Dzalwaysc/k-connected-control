function [A, b] = calculate_CBF(stack_p, stack_q,stack_v0_hat,Adj_matrix, b_0, etar,detar,stack_F,stack_G, stack_obstacle, index)
global R_sen R_c obstacle;

p_i = stack_p{index};  % 当前无人艇的位置信息
q_i = stack_q{index};  % 当前无人艇的速度信息
tar_q = stack_v0_hat{index}; %当前无人艇的期望速度信息
f_i = stack_F{index};

norm_p_io = zeros(length(obstacle),1);
% 预设参数
a = 5; % 无人艇最大加速度
D_c = 50;  % p感知距离
gamma = 1;
% rho_o = 1;  % 障碍物半径

% 初始化 A 和 b
A = [];
b = [];

% % 遍历障碍物
% for n = 1:length(stack_obstacle)
%     obstacle = stack_obstacle{n};
%     p_o = obstacle(1:2);  % 障碍物位置
%     v_o = obstacle(3:4);  % 障碍物速度
%     rho_o = obstacle(5);  % 障碍物半径
% 
%     p_io = p_i - p_o;
%     q_io = q_i - v_o;
% 
%     % 计算与障碍物相关的 CBF
%     norm_p_io = norm(p_i - p_o);
%     if norm_p_io < (D_c)
%         
%         h_io = p_io'*q_io/norm_p_io + sqrt(2*a*(norm_p_io-rho_o)); %%%需要改
%         A_o = -p_io';
%         b_o1 = a*p_io'*q_io/sqrt(2*a*(norm_p_io-rho_o));%%%需要改
%         b_o2 = norm_p_io*gamma*h_io^3;
%         b_o3 = norm(q_io)^2;
%         b_o4 = -(p_io'*q_io)^2 / norm_p_io^2;
%         b_o5 = p_io'*f_i;
% %         b_o6 = -norm_p_io;
% %         b_o6 = gamma*h_io;
%         if h_io <0
%             fprintf('Node %d is close to Node %d at distance %d\n', index, n, floor(norm_p_io));
%         end
% 
%         % 使用 CBF 定义计算 b
%         b_o = b_o1+b_o2+b_o3+b_o4+b_o5;  % 结合相对速度和距离
% 
%         A = [A; A_o];  % 添加到 A 矩阵
%         b = [b; b_o]; % 添加到 b 向量
%     end
% end

% % 势场法避障
% v_avoid_alpha = [0;0];
% dV_avoid = [0;0];
% for j=1:numel(stack_obstacle)
%     p_o = stack_obstacle{j}(1:2);  % 障碍物位置
%     v_o = stack_obstacle{j}(3:4);  % 障碍物速度
%     R_dan = stack_obstacle{j}(5);  % 障碍物半径
%     norm_pio = norm(p_i-p_o);
% 
%     if norm_pio <= R_sen
%         miu = R_dan/norm_pio;
%         alpha_k = (p_i - p_o)/norm_pio;
%         P = eye(2) - alpha_k * alpha_k';
%         p_j_hat = miu * p_i + eye(2)*(1-miu)*p_o;%虚拟避障领导者
%         norm_pij = norm(p_i-p_j_hat);
%         vene_j = P * q_i;
%         V_avoid = 1/ (norm_pio - R_dan)^2;
%         w_avoide = ((-2)/ (norm_pio * (1+ norm_pio)^3));
% %         w_avoide = 2;
%         w_ij = w_avoide;
%         %         dV_p = dV_p + w_ij * (y_i - y_j);
%         %         v_avoid_alpha = v_avoid_alpha + w_ij * (v - vene_j);
%         %         dV_avoid = [dV_p; 0];
%     else
%         w_ij = 0;
%         vene_j = q_i;
%         %         dV_p = dV_p + w_ij * (y_i - y_j);
%         %         v_avoid_alpha = v_avoid_alpha + w_ij * (v - vene_j);
%         %         dV_avoid = [dV_p; 0];
%     end
% 
%     dV_avoid = dV_avoid + w_ij * (p_i - p_o);
%     v_avoid_alpha = v_avoid_alpha + 1 * (q_i - vene_j);
% 
%     
% end
%     k1 = 1;
%     k2 = 1;
%     A_o = (q_i - vene_j)'*stack_G{index};
%     b_o = - k1*(q_i - vene_j)'*dV_avoid - k2* (q_i - vene_j)'*v_avoid_alpha;
% %     A_o = (q_i - v_o)'*stack_G{index};
% %     b_o = - k1*(q_i - v_o)'*dV_avoid - k2* (q_i - v_o)'*v_avoid_alpha;
%     A = [A; A_o];  % 添加到 A 矩阵 
%     b = [b; b_o]; % 添加到 b 向量
    

%% 势场法避障 结合版
v_avoid_alpha = [0;0];
dV_avoid = [0;0];
for j=1:numel(obstacle)
    p_o = obstacle{j}(1:2);  % 障碍物位置
    v_o = obstacle{j}(3:4);  % 障碍物速度
    R_dan = obstacle{j}(5);  % 障碍物半径
    norm_pio = norm(p_i-p_o);

    p_io = p_i - p_o;
    q_io = q_i - v_o;
    % q_io = tar_q - v_o;
    h_io = p_io'*q_io/norm_pio + sqrt(2*a*(norm_pio-R_dan)); %%%需要改
    if h_io < 0
        fprintf('Node %d is close to Obstacle %d at distance %d\n', index, j, floor(norm_pio));
    end

    if norm_pio <= R_sen
        miu = R_dan/norm_pio;
        alpha_k = (p_i - p_o)/norm_pio;
        P = eye(2) - alpha_k * alpha_k';
        p_j_hat = miu * p_i + eye(2)*(1-miu)*p_o;%虚拟避障领导者
        norm_pij = norm(p_i-p_j_hat);
        vene_j = P * q_i;
        V_avoid = 1/ (norm_pio - R_dan)^2;
        w_avoide = ((-2)/ (norm_pio * (1+ norm_pio)^3));
        w_avoide = 2;
        w_ij = w_avoide;
        %         dV_p = dV_p + w_ij * (y_i - y_j);
        %         v_avoid_alpha = v_avoid_alpha + w_ij * (v - vene_j);
        %         dV_avoid = [dV_p; 0];
        dV_avoid = dV_avoid + w_ij * (p_i - p_o);
        v_avoid_alpha = v_avoid_alpha + 1 * (q_i - vene_j);
         k1 = 1;
        k2 = 1;
        A_o = (q_i - vene_j)'*stack_G{index};
        b_o = - k1*(q_i - vene_j)'*dV_avoid - k2* (q_i - vene_j)'*v_avoid_alpha;
        % b_o = -(q_i - vene_j)'*stack_F{index}- k1*(q_i - vene_j)'*dV_avoid - k2* (q_i - vene_j)'*v_avoid_alpha;
%     A_o = (q_i - v_o)'*stack_G{index};
%     b_o = - k1*(q_i - v_o)'*dV_avoid - k2* (q_i - v_o)'*v_avoid_alpha;
    

    else
        w_ij = 0;
        vene_j = q_i;
        %         dV_p = dV_p + w_ij * (y_i - y_j);
        %         v_avoid_alpha = v_avoid_alpha + w_ij * (v - vene_j);
        %         dV_avoid = [dV_p; 0];
        A_o = [];
        b_o = [];
    end
% 
%     dV_avoid = dV_avoid + w_ij * (p_i - p_o);
%     v_avoid_alpha = v_avoid_alpha + 1 * (q_i - vene_j);

    A = [A; A_o];  % 添加到 A 矩阵 
    b = [b; b_o]; % 添加到 b 向量
end

A_rep_ij = [];
b_rep_ij = [];
dV_rep_ij = [0;0];
alpha_rep_ij = [0;0];
N = numel(stack_q);
ah = [0;0];
% 无人艇之间避碰
for j=1:N
    if j ~= index
    %  速度一致性
    ah = ah + Adj_matrix(index, j) * (stack_q{index}(1:2) - stack_q{j}(1:2));
    %  通信保持
        p_i = stack_p{index};
        p_j = stack_p{j}(1:2);
        norm_pij = norm(p_i-p_j);
        w_ij = Adj_matrix(index, j) * (norm_pij + R_c -2*R_sen)  / (norm_pij*((norm_pij - R_c)^3));
        dV_rep_ij = dV_rep_ij + w_ij * (p_i - p_j);
    end
end
alpha_rep_ij = ah + b_0(index) * (stack_q{index}(1:2) - detar(1:2));

dV_p_leader =  2*(stack_p{index} - etar(1:2));
dV_rep_ij = dV_rep_ij + b_0(index) * dV_p_leader;

k = 0.2;
k2 = 10;
% k2 = 0.5;% 太小艏向摇晃
s = stack_q{index}-stack_v0_hat{index};

k = 0.2;
k2 = 10;
% k2 = 0.5;% 太小艏向摇晃
s = stack_q{index}-detar;
A_rep_ij = s'*stack_G{index}; 
b_rep_ij = -s'*stack_F{index} -s'*dV_rep_ij - 4*s'*alpha_rep_ij;

A = [A; A_rep_ij];  % 添加到 A 矩阵 
    b = [b; b_rep_ij]; % 添加到 b 向量



% % 处理无人艇之间的相互影响
% for j = 1:length(stack_p)
%     if j ~= index  % 避免与自身计算
%         p_j = stack_p{j};  % 其他无人艇的位置
% 
%         % 计算与其他无人艇的距离和相对速度
%         distance_ij = norm(p_i - p_j);
%         rel_vel_ij = q_i - stack_q{j};  % 与其他无人艇的相对速度
% 
%         if distance_ij < D_c
%             % 为两无人艇互避设置 CBF
%             h_ij = D_c - distance_ij;  % CBF
%             a_ij = (p_i - p_j)' / distance_ij;  % 方向向量
% 
%             % 使用 CBF 导出 b
%             b_ij = rel_vel_ij * a_ij + h_ij;  % 结合相对速度和距离
%             A = [A; a_ij];  % 添加到 A 矩阵
%             b = [b; b_ij];  % 添加到 b 向量
%         end
%     end
% end
end
