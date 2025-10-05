function plot_k_connectivity_with_hierarchy(initial_positions, final_positions, target_relations, hierarchy)
Radius = 5; % 圆半径

% 获取初始位置和目标位置的数量
N = numel(initial_positions);

% 设置图形窗口
figure;
hold on;
axis equal;
% grid on;

% 绘制拓扑关系（有向箭头）
for j = 1:size(target_relations, 1)
    idx1 = target_relations(j, 2);
    idx2 = target_relations(j, 1);

    pos1 = final_positions{idx1};
    pos2 = final_positions{idx2};

    draw_arrow(pos1, pos2, Radius);
end

% 绘制目标位置（圆形障碍物）
for i = 1:N
    pos_final = final_positions{i};  % 获取目标位置
    theta = linspace(0, 2 * pi, 100); % 创建一系列角度
    x = Radius * cos(theta) + pos_final(1); % 计算 x 坐标
    y = Radius * sin(theta) + pos_final(2); % 计算 y 坐标
    plot(x, y, 'r'); % 绘制圆形障碍物
end

% 显示层次信息
for i = 1:N
    pos_final = final_positions{i};  % 获取目标位置
    text(pos_final(1), pos_final(2), num2str(hierarchy(i)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', 'FontSize', 12); % 标签层次信息
end

% 添加标签
set(gca,'FontSize',14);
xlabel('${x/m}$','Interpreter','latex'); ylabel('${y/m}$','Interpreter','latex');

% title('K-Connectivity of Autonomous Underwater Vehicles with Hierarchy');
% legend({'Target Positions', 'Connections', 'Topology Relations'}, 'Location', 'Best');

% 显示图形
hold off;
end

