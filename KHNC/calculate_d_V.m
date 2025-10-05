function [V, dV, wij] = calculate_d_V(stack_eta_err,stack_delta, A, b, index)
global R_max R_min;
y_i = stack_eta_err{index}(1:2);
N = size(b,1);
dV = [0; 0; 0];
dV_p = [0;0];
dV_phi = 0;
%% 易欣蕾
% for j=1:N
%     dij = stack_delta{index}(1:2) - stack_delta{j}(1:2);
%     y_j = stack_z1{j}(1:2);
%     wij =  A(index, j)*(2 * R_delta - 2 * norm(dij) -norm(y_i - y_j))/(R_delta - norm(dij) - norm(y_i - y_j))^2;
%     ah1 = ah1 + wij * (y_i - y_j);
%     ah2 = ah2 + A(index, j) * (stack_z1{index}(3) - stack_z1{j}(3));
%     ah = [ah1; ah2];
% end
%% 蜂拥
L = R_max - R_min;
i = index;
for j=1:N
    if j ~= i
        y_j = stack_eta_err{j}(1:2);
        norm_pij = norm(y_i-y_j);
        if norm_pij  <= R_max -5 
            V_avoid = (R_max - norm_pij) / (norm_pij - R_min)^2;
            V_connect = (norm_pij - R_min)^2 / (R_max - norm_pij);
            V = V_avoid + V_connect;
            w_avoide = A(index, j) * ((-2*L + norm_pij - R_min)/ (norm_pij * (norm_pij - R_min)^3));
            w_connect = A(index, j) * ((2*L - norm_pij + R_min) * (norm_pij - R_min) / (norm_pij * (L-norm_pij + R_min)^2));
            wij = w_avoide + w_connect;
%             wij =  A(index, j)*(-2*L^2 /(norm(y_i-y_j) * (norm(y_i-y_j) - R_min)^3) + 2*L^2 * (norm(y_i-y_j) - R_min)/ (norm(y_i-y_j) * ...
%                 (L^2-(norm(y_i-y_j) - R_min)^2)^2));
            dV_phi = dV_phi + A(index, j) * (stack_eta_err{index}(3) - stack_eta_err{j}(3));
        else
            wij = 0;
            dV_phi = dV_phi + 0;
      
        end
        dV_p = dV_p + wij * (y_i - y_j);        
        
    end

end
dV = [dV_p; dV_phi];
% dV = dV + b(index) * stack_eta_err{index};
norm_pij = norm(stack_eta_err{index}(1:2));
w_leader =  ((2*L - norm_pij + R_min) * (norm_pij - R_min) / (norm_pij * (L-norm_pij + R_min)^2));
dV_p_leader =  w_leader*stack_eta_err{index}(1:2);
dV_phi_leader = stack_eta_err{index}(3);
dV_leader = [dV_p_leader; dV_phi_leader];
% dV_leader =stack_eta_err{index};
dV = dV + b(index) * dV_leader;