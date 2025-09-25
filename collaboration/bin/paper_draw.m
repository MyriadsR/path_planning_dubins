clc; clear; close all;

% 定义起点和终点
Start = [0.0, 0.0, pi/4;
        0.0, 50.0, 0.0;
        0.0, 100.0, 7*pi/4];   % (x, y, 方向)
Goal = [100.0, 20.0, 7*pi/4;
        100.0, 50.0, 0;
        100.0, 80.0, pi/4];   % (x, y, 方向)

% 提取坐标和方向
x_start = Start(:,1);
y_start = Start(:,2);
theta_start = Start(:,3);

x_goal = Goal(:,1);
y_goal = Goal(:,2);
theta_goal = Goal(:,3);

% 计算箭头的方向
arrow_length = 10; % 箭头长度
x_arrow_start = x_start + arrow_length * cos(theta_start);
y_arrow_start = y_start + arrow_length * sin(theta_start);

x_arrow_goal = x_goal + arrow_length * cos(theta_goal);
y_arrow_goal = y_goal + arrow_length * sin(theta_goal);

% 绘图
figure; hold on;
axis equal;
xlabel('{\itx}/m'); ylabel('{\ity}/m');
title('Environments with obstacles');

% 绘制障碍物
obs = importdata("../../sample_planning/bin/obs.txt");
for i = 1:6
    plot(obs((i-1) * 5 + 1: (i-1) * 5 + 5, 1), obs((i-1) * 5 + 1: (i-1) * 5 + 5, 2), 'k', 'LineWidth',1.5);
    hold on
end

% 设置边框
xlim([min(x_start(1), x_goal(1)) - 20, max(x_start(1), x_goal(1)) + 20]);
ylim([min(y_start(1), x_goal(1)) - 20, max(y_start(1), x_goal(1)) + 20]);
box on;

% 绘制起点和终点
plot(x_start, y_start, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k');
plot(x_goal, y_goal, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k');

% 添加箭头表示方向
for i = 1:3
    quiver(x_start(i), y_start(i), cos(theta_start(i)), sin(theta_start(i)), arrow_length, 'k', 'LineWidth', 2, 'MaxHeadSize', 2);
    quiver(x_goal(i), y_goal(i), cos(theta_goal(i)), sin(theta_goal(i)), arrow_length, 'k', 'LineWidth', 2, 'MaxHeadSize', 2);
end


% 添加文字标签
text(x_start - 10, y_start - 5, 'Start', 'FontSize', 12, 'Color', 'k');
text(x_goal + 5, y_goal - 5, 'Goal', 'FontSize', 12, 'Color', 'k');

% 仅为 h1 和 h2 添加图例
% legend([h1, h2, h3], {'LSR', 'RSL', 'RSR'}, 'Location', 'southeast');
% hold off;

% 绘制路径
for j = 1:1:3

    STR = sprintf('../../dubins_curve/bin/output_rrt_dubins%d.txt', j-1);
    STR1 = sprintf('../../dubins_curve/bin/output_reverse%d.txt', j-1);
    STR2 = sprintf('rrt_elongation%d.txt', j-1);
    result2 = importdata(STR2);
    result = importdata(STR);
    result1 = importdata(STR1);
    
    file_name = sprintf('OB1%d.mat', j);
    save(file_name,"result")

    file_name1 = sprintf('OA1%d.mat', j);
    save(file_name1,"result2")

    % 绘制Dubins路径
    switch j
        case 1 
            color = 'b:';
        case 2 
            color = 'r:';
        case 3 
            color = 'g:';
        case 4 
            color = 'y-';
        case 5 
            color = 'c-';
        case 6 
            color = 'm-';
    end

    plot(result(:,1), result(:,2), color, 'LineWidth', 3)
    hold on

    % 计算Dubins长度
    n = size(result, 1);
    m = zeros(n - 1, 2);
    for i = 1:n-1
        m(i, 1) = result(i + 1, 1) - result(i, 1);
        m(i, 2) = result(i + 1, 2) - result(i, 2);
    end
    length1 = sum(sqrt(sum(m.^2, 2)))
    
    switch j
        case 1 
            color = 'b-';
        case 2 
            color = 'r-';
        case 3 
            color = 'g-';
        case 4 
            color = 'y-';
        case 5 
            color = 'c-';
        case 6 
            color = 'm-';
    end
    % 绘制增长之后的路径
    plot(result2(:,1), result2(:,2), color, 'LineWidth', 3)
    hold on
    axis equal

    n2 = size(result2, 1);
    m2 = zeros(n2 - 1, 2);
    for i = 1:n2-1
        m2(i, 1) = result2(i + 1, 1) - result2(i, 1);
        m2(i, 2) = result2(i + 1, 2) - result2(i, 2);
    end

    length2 = sum(sqrt(sum(m2.^2, 2)))
    
    % 绘制初始RRT路径
    switch j
        case 1 
            color = 'b*';
        case 2 
            color = 'r*';
        case 3 
            color = 'g*';
        case 4 
            color = 'y*';
        case 5 
            color = 'c*';
        case 6 
            color = 'm*';
    end
plot(result1(:,1), result1(:,2), color, 'MarkerSize', 10)
end

% axis tight; 
% set(gca, 'LooseInset', [0,0,0,0]);
% set(gca, 'Position', [0.1 0.1 0.85 0.85]);
% set(gcf, 'PaperPositionMode', 'auto');
% print('C:\Users\Lenovo\Desktop\graduate\undergraduate-thesis\images\collaboration6', '-dpng', '-r300')
