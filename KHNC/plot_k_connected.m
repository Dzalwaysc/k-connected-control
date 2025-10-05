hold off;
close all;
colors = [
    0.0000    0.4470    0.7410; % 深蓝色
    0.8500    0.3250    0.0980; % 橙色
    0.9290    0.6940    0.1250; % 明黄色
    0.4940    0.1840    0.5560; % 深紫色
    0.4660    0.6740    0.1880; % 明绿色
    0.3010    0.7450    0.9330; % 天蓝色
    0.6350    0.0780    0.1840; % 深红色
    0.6480    0.8150    0.2390; % 浅绿色
    0.9290    0.3880    0.1050; % 土黄色
    0.89      0.40      0.92; % 粉色
];
% 获取初始位置和目标位置的数量
% N = numel(initial_positions); % 总的无人艇数量
% M = numel(final_positions);   % 目标位置数量

% 设置图形窗口
figure('Position', [100, 100, 800, 600]); % [left, bottom, width, height]
grid on;
hold on;
axis equal;

global dynamic_obstacles; % 使用全局障碍物数据

%% 绘制障碍物
obstacle_handle = scatter(NaN, NaN, 'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.8 0.8 0.8],'LineWidth', 0.4);
for i = 1:length(dynamic_obstacles)
    obstacleCenter = dynamic_obstacles{i}(1:2); % 障碍物中心的坐标
    obstacleRadius = dynamic_obstacles{i}(5); % 障碍物的半径
    
    % 画出圆形障碍物并填充暗红色
    theta = linspace(0, 2*pi, 100); % 创建一系列角度
    x = obstacleRadius * cos(theta) + obstacleCenter(1); % 计算 x 坐标
    y = obstacleRadius * sin(theta) + obstacleCenter(2); % 计算 y 坐标
    fill(x, y, [0.8 0.8 0.8], 'EdgeColor', 'black'); % 填充暗红色，无边缘颜色
    hold on; % 保持图形打开，以便继续添加内容
end

%% 绘制初始位置（空心圆）并存储句柄
initial_handle = scatter(NaN, NaN, 'MarkerEdgeColor', [0.85,0.33,0.10], 'MarkerFaceColor', 'none','LineWidth', 1.5);
h_initial = gobjects(N, 1); % 创建存储句柄的数组0.85,0.33,0.10
for i = 1:N
    pos = follower{i}(1, :);  % 获取当前位置
%     h_initial(i) = scatter(pos(1), pos(2), 100, 'filled', 'MarkerFaceColor', colors(i, :));
    h_initial(i) = scatter(pos(1), pos(2), 120, 'MarkerEdgeColor', colors(i, :), 'MarkerFaceColor', 'none','LineWidth', 1.5);
end

%% 绘制危险位置（红色叉）并存储句柄
dangerous_handle = scatter(NaN, NaN, 'x', 'MarkerEdgeColor', 'r', 'LineWidth', 1.5);
h_dangerous = gobjects(size(dangerous_positions, 1), 1); % 创建存储句柄的数组
for i = 1:size(dangerous_positions,1)
    pos = dangerous_positions(i, :);  % 获取危险位置
    h_dangerous(i) = scatter(pos(1), pos(2), 120, 'x', 'MarkerEdgeColor', 'r', 'LineWidth', 2); % 红色叉
end

%% 绘制初始位置与目标位置之间的连接线（虚线）
h_connections = gobjects(N, 1); % 创建存储句柄的数组
for i = 1:N
    pos_initial = follower{i}(1, :);
    pos_final = target_positions{i};
    h_connections(i) = plot([pos_initial(1), pos_final(1)], ...
        [pos_initial(2), pos_final(2)], ...
        'k:','LineWidth', 1.2); % 虚线
end

%% 绘制拓扑关系（绿线）
h_topology = gobjects(size(target_relations, 1), 1); % 创建存储句柄的数组
for j = 1:size(target_relations, 1)
    idx1 = target_relations(j, 1);
    idx2 = target_relations(j, 2);

    pos1 = target_positions{idx1};
    pos2 = target_positions{idx2};

    h_topology(j) = plot([pos1(1), pos2(1)], ...
        [pos1(2), pos2(2)], ...
        '-.','Color', [0.54,0.84,0.08], 'LineWidth', 1.5); % 绿线
end

%% 绘制目标位置（五角星）
target_handle = plot(NaN, NaN, 'rp', 'Color','none', 'MarkerSize', 10,'MarkerFaceColor',[0.85,0.33,0.10], 'DisplayName', 'Target Position'); % 增大 MarkerSize
for i = 1:N
    % 获取目标位置
    target_pos = target_positions{i}; % 目标位置
    plot(target_pos(1), target_pos(2), 'p', 'Color', colors(i, :), 'MarkerSize', 15,'MarkerFaceColor',colors(i, :)); % 增大 MarkerSize
    hold on;
end

% 添加图例
lgd =legend([initial_handle, target_handle,obstacle_handle, h_topology(1), dangerous_handle], ...
    'Initial Configuration', 'Target Configuration','Obstacle', 'Topology Relations', 'Dangerous Positions', ...
    'Location', 'Best');

% 添加标签
set(gca,'FontSize',12);
set(gca,'FontName','Times New Roman');
set(lgd,'FontSize',12);
set(lgd,'FontName','Times New Roman');
xlabel('${x/m}$','Interpreter','latex');
ylabel('${y/m}$','Interpreter','latex');

% 显示图形
hold off;


