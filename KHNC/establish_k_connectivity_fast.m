function [target_positions, movements, target_relations, hierarchy, dangerous_positions, step_records] = establish_k_connectivity_fast(stack_eta, r, k)

N = numel(stack_eta);

% 初始位置
initial_positions = zeros(N,2);
for i = 1:N
    initial_positions(i, :) = stack_eta{i}(1:2);
end
final_positions = initial_positions;

moved = false(N, 1);
hierarchy = -1*ones(N,1);
target_relations = [];
dangerous_positions = [];
step_records = struct();
step_count = 0;

% 选中心最近的起点
center = mean(initial_positions, 1);
[~, start_index] = min(pdist2(initial_positions, center, 'euclidean'));
moved(start_index) = true;
hierarchy(start_index) = 0;

% 记录初始状态
step_count = step_count + 1;
step_records(step_count).positions = final_positions;
step_records(step_count).hierarchy = hierarchy;
step_records(step_count).target_relations = target_relations;
step_records(step_count).dangerous_positions = dangerous_positions;

% 形成初始 clique（k 个邻居向 start_index 同调）
[final_positions, moved, hierarchy, target_relations] = ...
    form_initial_clique_v2(final_positions, start_index, r, k, moved, hierarchy, target_relations);

% 记录初始 clique 的状态
step_count = step_count + 1;
step_records(step_count).positions = final_positions;
step_records(step_count).hierarchy = hierarchy;
step_records(step_count).target_relations = target_relations;
step_records(step_count).dangerous_positions = dangerous_positions;

% =============================
%   bestDist + 懒堆 初始化
% =============================
moved_indices   = find(moved);
remaining       = find(~moved);

% bestDist[v] = v 到 P' 的最近距离；bestMate[v] = 实现该距离的已加入点索引
bestDist  = inf(N,1);
bestMate  = zeros(N,1);

if ~isempty(remaining)
    % 对所有 remaining 计算一次到当前 P' 的最短距离（小规模初始化代价）
    D0 = pdist2(final_positions(remaining,:), final_positions(moved_indices,:), 'euclidean');
    [dmin, col] = min(D0, [], 2);
    bestDist(remaining) = dmin;
    bestMate(remaining) = moved_indices(col);

    % 建最小堆（键=bestDist[v]，值=v），采用“懒失效”策略：不做 decrease-key，改为 push 新键
    heap = heap_init();
    for ii = 1:numel(remaining)
        v = remaining(ii);
        heap = heap_push(heap, bestDist(v), v);
    end
else
    heap = heap_init();
end

% =============================
%   主循环
% =============================
while any(~moved)
    % 1) 弹堆顶，直到键与 bestDist 一致且该点仍未加入（懒校验）
    valid = false;
    v_index = -1;
    while ~valid
        [heap, key, vidx, emptyFlag] = heap_pop(heap);
        if emptyFlag
            % 保险：若堆空（理论上不应发生），退化扫描一个未加入点
            cand = find(~moved, 1);
            v_index = cand; 
            valid = true; 
            break;
        end
        if ~moved(vidx) && abs(key - bestDist(vidx)) <= 1e-12
            v_index = vidx;
            valid = true;
        end
        % 否则丢弃（过期键）
    end

    % 2) 找到 v_index 当前最近的已加入点 a_index（可用于记录/可视化）
    a_index = bestMate(v_index);
    target_relations = [target_relations; v_index, a_index];

    % 3) 取 v 的最近 k 个已加入邻居（精确 kNN；与原逻辑一致）
    moved_indices = find(moved);
    [~, nearest_k_in_moved] = pdist2(final_positions(moved_indices, :), ...
                                     final_positions(v_index, :), 'euclidean', 'Smallest', k);
    nearest_k_indices = moved_indices(nearest_k_in_moved);

    % 层级（延续你的定义：取邻居最大层级 + 1）
    hierarchy(v_index) = max(hierarchy(nearest_k_indices)) + 1;

    % 记录通信关系
    for j = 1:k
        target_relations = [target_relations; v_index, nearest_k_indices(j)];
    end

    % 4) QP 求 v 的目标位置（使用你的函数）
    [final_positions(v_index, :), dangerous_position] = ...
        move_to_connect_qp(final_positions(nearest_k_indices, :), final_positions(v_index, :), r);
    if ~isempty(dangerous_position)
        dangerous_positions(end + 1, :) = dangerous_position;
    end

    % 5) 把 v 标为已加入
    moved(v_index) = true;

    % 6) 增量更新：新加入的 v 可能缩短其他未加入点到 P' 的最近距离
    remaining = find(~moved);
    if ~isempty(remaining)
        dv = pdist2(final_positions(remaining, :), final_positions(v_index, :)); % 列向量
        improved = dv < bestDist(remaining);
        if any(improved)
            idx = remaining(improved);
            bestDist(idx) = dv(improved);
            bestMate(idx) = v_index;
            % 懒堆：不做 decrease-key，直接 push 新键；旧键在弹出时会被判定为过期
            for t = 1:numel(idx)
                heap = heap_push(heap, bestDist(idx(t)), idx(t));
            end
        end
    end

    % 7) 记录状态
    step_count = step_count + 1;
    step_records(step_count).positions = final_positions;
    step_records(step_count).hierarchy = hierarchy;
    step_records(step_count).target_relations = target_relations;
    step_records(step_count).dangerous_positions = dangerous_positions;
end

% 输出
target_positions = cell(N,1);
for index = 1:N
    target_positions{index} = final_positions(index,:)';
end
movements = sqrt(sum((final_positions - initial_positions).^2, 2));
end

% ========= 你已有的函数（声明即可引用） =========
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

% ========= 最小堆（懒堆）实现：键为 double，值为整型索引 =========
function heap = heap_init()
    heap.keys = zeros(0,1);
    heap.vals = zeros(0,1);
    heap.size = 0;
end

function heap = heap_push(heap, key, val)
    heap.size = heap.size + 1;
    i = heap.size;
    if numel(heap.keys) < heap.size
        heap.keys(end+1) = 0;
        heap.vals(end+1) = 0;
    end
    heap.keys(i) = key;
    heap.vals(i) = val;
    % 上滤
    while i > 1
        p = floor(i/2);
        if heap.keys(p) <= heap.keys(i), break; end
        [heap.keys(p), heap.keys(i)] = deal(heap.keys(i), heap.keys(p));
        [heap.vals(p), heap.vals(i)] = deal(heap.vals(i), heap.vals(p));
        i = p;
    end
end

function [heap, key, val, emptyFlag] = heap_pop(heap)
    if heap.size == 0
        key = []; val = []; emptyFlag = true; return;
    end
    emptyFlag = false;
    key = heap.keys(1); val = heap.vals(1);
    % 将最后元素移到根并下滤
    heap.keys(1) = heap.keys(heap.size);
    heap.vals(1) = heap.vals(heap.size);
    heap.size = heap.size - 1;
    i = 1;
    while true
        l = 2*i; r = l+1; smallest = i;
        if l <= heap.size && heap.keys(l) < heap.keys(smallest), smallest = l; end
        if r <= heap.size && heap.keys(r) < heap.keys(smallest), smallest = r; end
        if smallest == i, break; end
        [heap.keys(i), heap.keys(smallest)] = deal(heap.keys(smallest), heap.keys(i));
        [heap.vals(i), heap.vals(smallest)] = deal(heap.vals(smallest), heap.vals(i));
        i = smallest;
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