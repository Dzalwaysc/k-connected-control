hold off;
close all;
% colors = lines(10); % 使用MATLAB预定义的10种不同颜色
% colors = [
%     0         0.4470    0.7410; % 蓝色
%     0.8500    0.3250    0.0980; % 橙色
%     0.9290    0.6940    0.1250; % 黄色
%     0.4940    0.1840    0.5560; % 紫色
%     0.4660    0.6740    0.1880; % 绿色
%     0.3010    0.7450    0.9330; % 天蓝色
%     0.6350    0.0780    0.1840; % 深红色
%     0         0.4470    0.7410; % 蓝色
%     0.8500    0.3250    0.0980; % 橙色
%     0.9290    0.6940    0.1250; % 黄色
%     ];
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

%% 运动轨迹
% figure(1);
% hold on; % 确保所有无人艇的轨迹绘制在同一个图中
% legend_entries = cell(1, N);
% plot_handles = gobjects(1, N);
% for i = 1:N
%     plot_handles(i) = plot(follower{i}(:, 1), follower{i}(:, 2), 'Color', colors(i, :), 'LineWidth', 2);
%     hold on;
%     legend_entries{i} = sprintf('Follower %d', i);
% end
% legend(plot_handles, legend_entries, 'NumColumns', 2);
% % set(gca,'FontName','Times New Roman','FontSize',ftsize);
% set(gca,'FontSize',14);
% xlabel('${x/m}$','Interpreter','latex'); ylabel('${y/m}$','Interpreter','latex');
%% 运动轨迹
figure('Position', [100, 100, 800, 600]); % 设置合适的左侧、底边和宽高
hold on; % 确保所有无人艇的轨迹绘制在同一个图中
% legend_entries = cell(1, N + 2); % 增加两个图例：初始位置和目标位置
% plot_handles = gobjects(1, N + 2); % 增加两个图例句柄
legend_entries = cell(1, N); % 增加两个图例：初始位置和目标位置
plot_handles = gobjects(1, N); % 增加两个图例句柄

% 遍历障碍物
for i = 1:length(dynamic_obstacles)
    obstacleCenter = dynamic_obstacles{i}(1:2); % 障碍物中心的坐标
    obstacleRadius = dynamic_obstacles{i}(5); % 障碍物的半径
    
    % 画出圆形障碍物并填充暗红色
    theta = linspace(0, 2*pi, 100); % 创建一系列角度
    x = obstacleRadius * cos(theta) + obstacleCenter(1); % 计算 x 坐标
    y = obstacleRadius * sin(theta) + obstacleCenter(2); % 计算 y 坐标
    fill(x, y, [0.6, 0, 0], 'EdgeColor', 'none'); % 填充暗红色，无边缘颜色
    hold on; % 保持图形打开，以便继续添加内容
end

% 绘制初始位置（十字）
initial_handle = plot(NaN, NaN, '+', 'Color', [0.5, 0.5, 0.5], 'MarkerSize', 10, 'LineWidth', 2, 'DisplayName', 'Initial Position');
for i = 1:N
    % 获取初始位置
    initial_pos = follower{i}(1, :); % 初始位置是轨迹的第一个点
    plot(initial_pos(1), initial_pos(2), '+', 'Color', colors(i, :), 'MarkerSize', 10, 'LineWidth', 2);
    hold on;
end

% 绘制目标位置（五角星）
target_handle = plot(NaN, NaN, 'rp', 'Color', 'k', 'MarkerSize', 5,'MarkerFaceColor','r', 'DisplayName', 'Target Position'); % 增大 MarkerSize
for i = 1:N
    % 获取目标位置
    target_pos = target_positions{i}; % 目标位置
    plot(target_pos(1), target_pos(2), 'p', 'Color', colors(i, :), 'MarkerSize', 10,'MarkerFaceColor','r'); % 增大 MarkerSize
    hold on;
end

% 绘制运动轨迹
for i = 1:N
    plot_handles(i) = plot(follower{i}(:, 1), follower{i}(:, 2), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('Follower %d', i));
    hold on;
    legend_entries{i} = sprintf('Follower %d', i);
end

% % 添加初始位置和目标位置的图例
% legend_entries{N + 1} = 'Initial Position';
% legend_entries{N + 2} = 'Target Position';
% plot_handles(N + 1) = initial_handle;
% plot_handles(N + 2) = target_handle;

% 添加图例
lgd=legend(plot_handles, legend_entries, 'NumColumns', 5);

% 设置字体和标签
set(gca,'FontSize',14);
xlabel('${x/m}$','Interpreter','latex'); ylabel('${y/m}$','Interpreter','latex');

% 调整坐标轴范围（确保五角星完全显示）
% axis equal; % 自动调整坐标轴范围
axis tight; % 自动调整坐标轴范围
margin = 1.5; % 增加边距
xlim([min(cellfun(@(x) min(x(:, 1)), follower)) - margin, max(cellfun(@(x) max(x(:, 1)), follower)) + margin]);
ylim([min(cellfun(@(x) min(x(:, 2)), follower)) - margin, max(cellfun(@(x) max(x(:, 2)), follower)) + margin]);

% 这里增加了 axes 的 Position 设置来改变图的占比
ax = gca; % 获取当前坐标轴
set(ax, 'Position', [0.1, 0.1, 0.7, 0.7]); % 调整坐标轴的位置和大小，设置 [left, bottom, width, height]
set(gca,'FontSize',12);
set(gca,'FontName','Times New Roman');
set(lgd,'FontSize',12);
set(lgd,'FontName','Times New Roman');
% % %% 控制输入
% for i = 1:N
%     figure(N+i);
%     hold on; % 在每个图窗中确保所有轨迹绘制在同一个图中
% 
%     % 存储绘图句柄
%     h = gobjects(2,1); % 初始化绘图句柄数组
% 
%     % 绘制每个无人艇的 'u', 'v', 'phi' 轨迹
%     h(1) = plot(Time, store_tao{i}(:, 1), 'r'); % 'u' 轨迹
%     h(2) = plot(Time, store_tao{i}(:, 2), 'y'); % 'phi' 轨迹
% 
%     % 设置图例，每个图窗的图例只显示一次
%     legend(h, {'tau_u','tau_r'}, 'NumColumns', 1); % 设置图例，并将 NumColumns 改为 1
% 
%     % 设置图形属性
%     set(gca,'FontSize',14);
%     xlabel('${t\ [s]}$','Interpreter','latex');
% %     ylabel('${\tau \ [N]}$','Interpreter','latex');
%     ylabel(sprintf('$$\\tau_{%d} \\ [N]$$', i), 'Interpreter', 'latex');
% 
% end

% for i = 1:N
%     figure(2*N+i);
%     hold on; % 在每个图窗中确保所有轨迹绘制在同一个图中
% 
%     % 存储绘图句柄
%     h = gobjects(2,1); % 初始化绘图句柄数组
% 
%     % 绘制每个无人艇的 'u', 'v', 'phi' 轨迹
%     h(1) = plot(Time, store_s{i}(:, 1), 'b'); % 'u' 轨迹
%     h(2) = plot(Time, store_s{i}(:, 2), 'r'); % 'v' 轨迹
% %     h(3) = plot(Time, store_s{i}(:, 3), 'y'); % 'phi' 轨迹
% 
%     % 设置图例，每个图窗的图例只显示一次
%     legend(h, {'s_u','s_r'}, 'NumColumns', 1); % 设置图例，并将 NumColumns 改为 1
% 
%     % 设置图形属性
%     set(gca,'FontSize',14);
%     xlabel('${t\ [s]}$','Interpreter','latex');
%     ylabel('${s}$','Interpreter','latex');
% end

% % 领导者估计速度
% figure(31)
% legend_entries = cell(1, N);
% plot_handles = gobjects(1, N);
% for i = 1:N
%     plot_handles(i) = plot(Time, store_virtual_vene{i}(:,1),'Color', colors(i, :), 'LineWidth', 2);
%     hold on;
%     legend_entries{i} = sprintf('跟随者 %d', i);
% end
% legend(plot_handles, legend_entries, 'NumColumns', 2);
% % set(gca,'FontName','Times New Roman','FontSize',ftsize);
% set(gca,'FontSize',14);
% xlabel('t(s)'); ylabel('${\hat{u}\ [m/s]}$','Interpreter','latex');
% 
% figure(32)
% legend_entries = cell(1, N);
% plot_handles = gobjects(1, N);
% for i = 1:N
%     plot_handles(i) = plot(Time, store_virtual_vene{i}(:,2),'Color', colors(i, :), 'LineWidth', 2);
%     hold on;
%     legend_entries{i} = sprintf('跟随者 %d', i);
% end
% legend(plot_handles, legend_entries, 'NumColumns', 2);
% % set(gca,'FontName','Times New Roman','FontSize',ftsize);
% set(gca,'FontSize',14);
% xlabel('t(s)'); ylabel('${\hat{v}\ [m/s]}$','Interpreter','latex');

% % %% 控制输入
% for i = 1:N
%     figure(2*N+i);
%     hold on; % 在每个图窗中确保所有轨迹绘制在同一个图中
% 
%     % 绘制每个无人艇的 'u', 'v', 'phi' 轨迹
%     plot(Time, store_virtual_vene{i}(:,2),'Color', colors(i, :), 'LineWidth', 2);
% 
%     % 设置图形属性
%     set(gca,'FontSize',14);
%     xlabel('${t\ [s]}$','Interpreter','latex');
%     ylabel(sprintf('$$\\hat{v}_{%d} \\ [m/s]$$', i), 'Interpreter', 'latex');
% %     ylabel(sprintf('$$\\tau_{%d} \\ [N]$$', i), 'Interpreter', 'latex');
% 
% end