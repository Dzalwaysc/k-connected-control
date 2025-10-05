function plot_k_connectivity_steps(step_records, save_figures)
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
    0.5000    0.5000    0.5000; % 灰色
];    

% 获取步骤总数
    num_steps = numel(step_records);

    % 是否保存图像文件
    if nargin < 2
        save_figures = false; % 默认不保存
    end

    % 遍历每一步并绘制
    for step = 1:num_steps
        % 创建新的图形窗口
        figure('Position', [100, 100, 500, 300]); % [left, bottom, width, height]
        grid on;
        hold on;
        axis equal;
        xlim([45, 320]);
        ylim([50, 300]);
        xlabel('${x/m}$', 'Interpreter', 'latex'); 
        ylabel('${y/m}$', 'Interpreter', 'latex');
        set(gca, 'FontSize', 14);

        % 获取当前步骤的数据
        positions = step_records(step).positions;
        hierarchy = step_records(step).hierarchy;
        target_relations = step_records(step).target_relations; 
        global dynamic_obstacles; % 使用全局障碍物数据

        %% 绘制障碍物
        for i = 1:length(dynamic_obstacles)
            obstacleCenter = dynamic_obstacles{i}(1:2); % 障碍物中心的坐标
            obstacleRadius = dynamic_obstacles{i}(5); % 障碍物的半径
            
            % 画出圆形障碍物并填充暗红色
            theta = linspace(0, 2 * pi, 100); % 创建一系列角度
            x = obstacleRadius * cos(theta) + obstacleCenter(1); % 计算 x 坐标
            y = obstacleRadius * sin(theta) + obstacleCenter(2); % 计算 y 坐标
            fill(x, y, [0.8, 0.8, 0.8], 'EdgeColor', 'k'); % 填充灰色，边缘黑色
        end
        
        % 绘制拓扑关系（有向箭头）
        for j = 1:size(target_relations, 1)
            idx1 = target_relations(j, 2);
            idx2 = target_relations(j, 1);

            pos1 = positions(idx1, :);
            pos2 = positions(idx2, :);

            draw_arrow(pos1, pos2, 5); % 5 是圆的半径
        end

        % 绘制目标位置信息（根据层级信息）
        for i = 1:size(positions, 1)
            pos_final = positions(i, :);  % 获取目标位置
            theta = linspace(0, 2 * pi, 100); % 创建一系列角度
            
            if hierarchy(i) == -1
                % 绘制实心灰色圆（未标记的无人艇）
%                 fill(5 * cos(theta) + pos_final(1), 5 * sin(theta) + pos_final(2), [1 1 1]); % 灰色
                scatter(pos_final(1), pos_final(2), 120, 'MarkerEdgeColor', colors(i, :), 'MarkerFaceColor', 'none','LineWidth', 1.5);
            else
                % 绘制绿色边空心圆（标记过的无人艇）
%                 plot(5 * cos(theta) + pos_final(1), 5 * sin(theta) + pos_final(2), 'g','LineWidth', 1.5); % 绿色边缘
                plot(pos_final(1), pos_final(2), 'p', 'Color',colors(i, :), 'MarkerSize', 14,'MarkerFaceColor','none'); % 增大 MarkerSize
    
                % 标注层级信息
                text(pos_final(1), pos_final(2), num2str(hierarchy(i)), 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', 'FontSize', 12);
            end
        end

        % % 添加标题
        % title(sprintf('Step %d', step));
        
        % 只添加三个图例项
        h_unmarked = plot(nan, nan, 'o', 'MarkerFaceColor', 'none', 'MarkerEdgeColor', [0.85,0.33,0.10], 'DisplayName', 'Unlabeled'); 
        h_marked = plot(nan, nan, 'o', 'MarkerFaceColor', 'none', 'MarkerEdgeColor', 'g', 'DisplayName', 'Labeled'); 
        h_marked = plot(NaN, NaN, 'rp', 'Color','none', 'MarkerSize', 10,'MarkerFaceColor',[0.85,0.33,0.10], 'DisplayName', 'Labeled'); % 增大 MarkerSize
        h_arrow = plot(nan, nan, 'r', 'DisplayName', 'Topology Relations'); 
        obstacle_handle = scatter(NaN, NaN, 'MarkerEdgeColor', 'k', 'MarkerFaceColor', [0.8 0.8 0.8],'LineWidth', 0.4);

        % 使用手动指定位置的方法
%         legend([h_unmarked, h_marked, h_arrow], 'Position', [0.45, 0.8, 0.1, 0.1]); % 更新为您想要的x, y位置及大小
        lgd = legend([h_unmarked, h_marked], 'Position', [0.45, 0.8, 0.1, 0.1]); % 更新为您想要的x, y位置及大小


        
        set(gca,'FontSize',12);
        set(gca,'FontName','Times New Roman');
        set(lgd,'FontSize',12);
        set(lgd,'FontName','Times New Roman');

        % 保存图像文件（可选）
        if save_figures
            saveas(gcf, sprintf('step_%d.png', step)); % 保存为 PNG 文件
        end
        hold off;
    end
end

function draw_arrow(start_pos, end_pos, radius)
    % 计算箭头的长度和宽度
    arrow_len = 2;
    arrow_width = 1.5;

    % 计算箭头的起始和结束坐标
    x1 = start_pos(1); y1 = start_pos(2);
    x2 = end_pos(1); y2 = end_pos(2);

    % 计算起始点和结束点沿着指向线缩进半径
    angle_start = atan2(y2 - y1, x2 - x1);
    arrow_start = [x1 + radius * cos(angle_start), y1 + radius * sin(angle_start)];

    angle_end = atan2(y1 - y2, x1 - x2);
    arrow_end = [x2 + radius * cos(angle_end), y2 + radius * sin(angle_end)];

    % 计算箭头的方向
    distance = sqrt((arrow_end(1) - arrow_start(1))^2 + (arrow_end(2) - arrow_start(2))^2);

    x = arrow_end(1) - arrow_start(1);
    y = arrow_end(2) - arrow_start(2);
    Sita = atan2(y, x);

    Point4 = [0 0]; Point5 = [0 0]; Point3 = [0 0];

    Point4(1) = arrow_start(1) + (distance - arrow_len) * cos(Sita);
    Point4(2) = arrow_start(2) + (distance - arrow_len) * sin(Sita);

    Point3(1) = Point4(1) + arrow_width * sin(Sita);
    Point3(2) = Point4(2) - arrow_width * cos(Sita);

    Point5(1) = Point4(1) - arrow_width * sin(Sita);
    Point5(2) = Point4(2) + arrow_width * cos(Sita);
    
    % 画箭头
    plot([arrow_start(1), Point4(1)], [arrow_start(2), Point4(2)], '-.','Color', [0.54,0.84,0.08], 'LineWidth', 1.5); % 箭头主线
%     fill([Point3(1), Point4(1), Point5(1)], [Point3(2), Point4(2), Point5(2)], 'r'); % 箭头尾部
end
