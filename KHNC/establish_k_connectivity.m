function [target_positions, movements, target_relations, hierarchy, dangerous_positions, step_records] = establish_k_connectivity(stack_eta, r, k)
N = numel(stack_eta);

for i = 1:N
    initial_positions(i, 1:2) = stack_eta{i}(1:2);
end

final_positions = initial_positions; 
moved = false(N, 1); % 标记哪些无人艇已经被移动
hierarchy = -1*ones(N,1); % 层级信息
target_relations = []; % 记录通信关系
dangerous_positions = []; % 存储危险位置
step_records = struct(); % 存储每一步的变化
step_count = 0; % 记录步骤数

% 找到所有节点的几何中心
center = mean(initial_positions, 1);
% 找到距离中心最近的点作为起始点
[~, start_index] = min(pdist2(initial_positions, center, 'euclidean'));
moved(start_index) = true;
hierarchy(start_index) = 0;

% 记录初始状态
step_count = step_count + 1;
step_records(step_count).positions = final_positions;
step_records(step_count).hierarchy = hierarchy;
step_records(step_count).target_relations = target_relations;
step_records(step_count).dangerous_positions = dangerous_positions;

% 选择与起始点最近的 k 个邻居，并通过同调变换将它们移动到一个位置
[final_positions, moved, hierarchy, target_relations] = form_initial_clique_v2(final_positions, start_index, r, k, moved, hierarchy, target_relations);

% 记录初始 clique 的状态
step_count = step_count + 1;
step_records(step_count).positions = final_positions;
step_records(step_count).hierarchy = hierarchy;
step_records(step_count).target_relations = target_relations;
step_records(step_count).dangerous_positions = dangerous_positions;

% 逐步扩展集群，使每个新加入的节点保持 k 连通性
while sum(moved) < N
    % 找到未加入集群的节点中距离集群最近的节点 v
    remaining_indices = find(~moved);  % 未移动节点的索引
    moved_indices = find(moved);       % 已移动节点的索引

    % 计算距离矩阵，D(i,j) 表示 remaining_indices(i) 到 moved_indices(j) 的距离
    D = pdist2(final_positions(remaining_indices, :), final_positions(moved_indices, :), 'euclidean');

    % 找到最近的已移动节点 a 和最近的未移动节点 v
    [min_distances, nearest_moved_indices] = min(D, [], 2);
    [~, nearest_index_in_remaining] = min(min_distances);

    % 获取对应的全局索引
    a_index = moved_indices(nearest_moved_indices(nearest_index_in_remaining)); % 最近的已移动节点 a 的索引
    v_index = remaining_indices(nearest_index_in_remaining); % 最近的未移动节点 v 的索引

    % 记录通信关系
    target_relations = [target_relations; v_index, a_index];

    % 找到 v 的最近 k 个邻居（包括 a 自身）
    [~, nearest_k_indices_in_moved] = pdist2(final_positions(moved_indices, :), final_positions(v_index, :), 'euclidean', 'Smallest', k);
    % 将这些邻居转换为全局索引
    nearest_k_indices = moved_indices(nearest_k_indices_in_moved);
    
    % 计算新成员的层级值
    new_member_hierarchy = max(hierarchy(nearest_k_indices)) + 1;  % 找到最大的层级并加1
    hierarchy(v_index) = new_member_hierarchy; % 更新新成员的层级

    % 记录通信关系
    for j = 1:k
        target_relations = [target_relations; v_index, nearest_k_indices(j)];
    end

    % 实际移动 v，并保存新的期望位置
    [final_positions(v_index, :), dangerous_position] = move_to_connect_qp(final_positions(nearest_k_indices, :), final_positions(v_index, :), r);
    
    % 如果存在危险位置，存储该位置
    if ~isempty(dangerous_position)
        dangerous_positions(end + 1, :) = dangerous_position;  % 假设以行加
    end

    moved(v_index) = true; % 标记 v 为已移动

    % 记录当前步骤的状态
    step_count = step_count + 1;
    step_records(step_count).positions = final_positions;
    step_records(step_count).hierarchy = hierarchy;
    step_records(step_count).target_relations = target_relations;
    step_records(step_count).dangerous_positions = dangerous_positions;
end

for index=1:N
    target_positions{index} = final_positions(index,:)';
end

% 计算每个无人艇的移动距离
movements = sqrt(sum((final_positions - initial_positions).^2, 2));
end

function [positions, moved, hierarchy, target_relations] = form_initial_clique_v2(positions, start_index, r, k, moved, hierarchy, target_relations)
% 找到与起始点最近的 k+1 个邻居
[~, nearest_k_indices] = pdist2(positions, positions(start_index, :), 'euclidean', 'Smallest', k + 1);
nearest_k_indices(nearest_k_indices == start_index) = []; % 去掉起始点自己

% 通过以起始点为中心的同调变换将这些邻居节点移动到新的位置
for i = 1:k
    positions(nearest_k_indices(i), :) = homothetic_transform(positions(start_index, :), positions(nearest_k_indices(i), :), r);
    moved(nearest_k_indices(i)) = true;
    hierarchy(nearest_k_indices(i)) = i; % i 表示离起始点的距离层级
    % 记录通信关系
    target_relations = [target_relations; nearest_k_indices(i), start_index];
end

% 记录初始k个节点之间的相互关系
for i = 1:k
    for j = i+1:k
        target_relations = [target_relations; nearest_k_indices(i), nearest_k_indices(j)];
    end
end
end


function new_position = homothetic_transform(start_pos, current_pos, r)

% 计算当前节点相对于起始点的方向
direction = current_pos - start_pos;
distance = norm(direction);

% 计算缩放因子，使得移动后的节点与起始点的距离符合通信半径
if distance > r
    scale = r / distance;
else
    scale = 1;
end

% 计算新位置：起始点 + 缩放后的方向向量
new_position = start_pos + scale * direction;
end

%% 没有障碍物约束的1.0
% function new_position = move_to_connect(neighbor_positions, v_pos, r)
%     % 计算所有邻居的几何中心
%     center = mean(neighbor_positions, 1);
%
%     % 将 v 通过同调变换移动到距离几何中心 r 的位置
%     new_position = homothetic_transform(center, v_pos, r);
%
%     % 检查并调整 new_position，使得它与所有邻居的距离都在 r 以内
%     for i = 1:size(neighbor_positions, 1)
%         direction_to_neighbor = neighbor_positions(i, :) - new_position;
%         distance_to_neighbor = norm(direction_to_neighbor);
%
%         if distance_to_neighbor > r
%             % 如果距离超过了 r，进一步调整 new_position 使其靠近该邻居
%             new_position = homothetic_transform(neighbor_positions(i, :), new_position, r);
%         end
%     end
% end


%% 能用 就是障碍物数量要与k一致
% function [new_position, dangerous_positions] = move_to_connect_qp(neighbor_positions, v_pos, r)
%     global obstacle R_c; % 使用全局障碍物数据
%     dangerous_positions = []; % 初始化危险位置数组
% 
%     % 目标函数：最小化到当前被控无人艇的位置的距离
%     objective = @(p) (p(1) - v_pos(1))^2 + (p(2) - v_pos(2))^2;
% 
%     % 定义邻居约束
%     neighbor_constraints = @(p) arrayfun(@(i) (p(1) - neighbor_positions(i, 1))^2 + (p(2) - neighbor_positions(i, 2))^2 - r^2, 1:size(neighbor_positions, 1));
% 
%     % 初始猜测位置
%     initial_guess = v_pos;
% 
%     % 运行 fmincon 计算临时位置（不考虑障碍物）
%     options = optimoptions('fmincon', 'Display', 'off', 'Algorithm', 'sqp');
%     temp_position = fmincon(objective, initial_guess, [], [], [], [], [], [], @(p) deal(neighbor_constraints(p), []), options);
% 
%     % 检查临时位置是否安全
%     is_safe = true; % 假设临时位置是安全的
%     for i = 1:numel(obstacle)
%         distance_to_obstacle = norm(temp_position(1:2) - obstacle{i}(1:2)');
%         % fprintf('temp_position: [%f, %f], obstacle position: [%f, %f], obstacle radius: %f, R_c: %f, distance_to_obstacle: %f\n', ...
%         % temp_position(1), temp_position(2), obstacle{i}(1), obstacle{i}(2), obstacle{i}(5), R_c, distance_to_obstacle);
%         if distance_to_obstacle < obstacle{i}(5) + R_c
%             is_safe = false; % 若与障碍物过近，则不安全
%             dangerous_positions = [dangerous_positions; temp_position]; % 存储危险位置
%             break; % 找到一个障碍物后即可结束检查
%         end
%     end
% 
%     % 如果临时位置不安全，则重新计算考虑障碍物约束后的最终位置
%     if ~is_safe
%         % 定义障碍物约束
%         obstacle_constraints = @(p) arrayfun(@(i) (obstacle{i}(5) + R_c)^2 - (p(1) - obstacle{i}(1))^2 - (p(2) - obstacle{i}(2))^2, 1:numel(obstacle));
% 
%         % 合并约束
%         nonlcon = @(p) deal([neighbor_constraints(p); obstacle_constraints(p)], []); % 不等式约束，返回相应输出
% 
%         % 计算最终位置
%         new_position = fmincon(objective, initial_guess, [], [], [], [], [], [], nonlcon, options);
%     else
%         % 如果安全，则直接返回临时位置
%         new_position = temp_position;
%     end
% end

function [new_position, dangerous_positions] = move_to_connect_qp(neighbor_positions, v_pos, r)
global obstacle R_c;
dangerous_positions = []; % 存储危险位置

% --------------------------
% 目标函数：最小化当前位置到期望位置的距离
% --------------------------
objective = @(p) (p(1) - v_pos(1))^2 + (p(2) - v_pos(2))^2;

% --------------------------
% 约束条件定义（关键修改部分）
% --------------------------
% 邻居约束（强制返回列向量）
neighbor_constraints = @(p) arrayfun(@(i) ...
    (p(1) - neighbor_positions(i,1))^2 + (p(2) - neighbor_positions(i,2))^2 - r^2, ...
    (1:size(neighbor_positions,1))' ... % 使用列索引确保返回列向量
);

% 障碍物约束（自动处理空障碍物情况）
obstacle_constraints = @(p) arrayfun(@(i) ...
    (obstacle{i}(5) + R_c)^2 - (p(1) - obstacle{i}(1))^2 - (p(2) - obstacle{i}(2))^2, ...
    (1:numel(obstacle))' ... % 使用列索引
);

% --------------------------
% 合并约束条件（修复维度问题）
% --------------------------
nonlcon = @(p) deal(...
    [neighbor_constraints(p); obstacle_constraints(p)], ... % 垂直拼接列向量
    [] ... % 无等式约束
);

% --------------------------
% 优化求解
% --------------------------
options = optimoptions('fmincon',...
    'Display', 'off',...
    'Algorithm', 'sqp');

% 第一次尝试：不考虑障碍物
temp_position = fmincon(objective, v_pos, [], [], [], [], [], [], ...
    @(p) deal(neighbor_constraints(p), []), options);

% --------------------------
% 安全性检查
% --------------------------
is_safe = true;
for i = 1:numel(obstacle)
    dist = norm(temp_position - obstacle{i}(1:2)');
    if dist < obstacle{i}(5) + R_c
        is_safe = false;
        dangerous_positions = [dangerous_positions; temp_position];
        break;
    end
end

% --------------------------
% 二次优化（如果不安全）
% --------------------------
if ~is_safe
    new_position = fmincon(objective, v_pos, [], [], [], [], [], [], nonlcon, options);
else
    new_position = temp_position;
end

% --------------------------
% 调试验证（可选）
% --------------------------
% 检查最终位置是否满足所有约束
final_neighbor_violation = any(neighbor_constraints(new_position) > 0);
final_obstacle_violation = any(obstacle_constraints(new_position) > 0);

if final_neighbor_violation || final_obstacle_violation
    warning('最终位置违反约束: 邻居=%d, 障碍物=%d',...
        final_neighbor_violation, final_obstacle_violation);
end
end