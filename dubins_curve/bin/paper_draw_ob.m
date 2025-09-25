clc; clear; close all;

% 定义起点和终点
Start = [0.0, 0.0, pi/2];   % (x, y, 方向)
Goal = [100.0, 100.0, 0];   % (x, y, 方向)

% 提取坐标和方向
x_start = Start(1);
y_start = Start(2);
theta_start = Start(3);

x_goal = Goal(1);
y_goal = Goal(2);
theta_goal = Goal(3);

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
title('有障碍物环境');

% 绘制障碍物
obs = importdata("../../sample_planning/bin/obs.txt");
for i = 1:6
    plot(obs((i-1) * 5 + 1: (i-1) * 5 + 5, 1), obs((i-1) * 5 + 1: (i-1) * 5 + 5, 2), 'k', 'LineWidth',1.5);
    hold on
end

% 设置边框
xlim([min(x_start, x_goal) - 20, max(x_start, x_goal) + 20]);
ylim([min(y_start, y_goal) - 20, max(y_start, y_goal) + 20]);
box on;

% 绘制起点和终点
plot(x_start, y_start, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k');
plot(x_goal, y_goal, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k');

% 添加箭头表示方向
quiver(x_start, y_start, cos(theta_start), sin(theta_start), arrow_length, 'k', 'LineWidth', 2, 'MaxHeadSize', 2);
quiver(x_goal, y_goal, cos(theta_goal), sin(theta_goal), arrow_length, 'k', 'LineWidth', 2, 'MaxHeadSize', 2);

% 添加文字标签
text(x_start + 5, y_start - 5, 'Start', 'FontSize', 12, 'Color', 'k');
text(x_goal + 5, y_goal - 5, 'Goal', 'FontSize', 12, 'Color', 'k');

% 仅为 h1 和 h2 添加图例
% legend([h1, h2, h3], {'LSR', 'RSL', 'RSR'}, 'Location', 'southeast');
% hold off;

% 绘制路径
for j = 1:1:3

    STR = sprintf('output_rrt_dubins%d.txt', j-1);
    STR1 = sprintf('output_reverse%d.txt', j-1);
    result = importdata(STR);
    result1 = importdata(STR1);
    
    switch j
        case 1 
            color = 'k-';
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

    plot(result(:,1), result(:,2), color, 'LineWidth', 3)
    hold on

    switch j
        case 1 
            color = 'k*';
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
set(gca, 'LooseInset', [0,0,0,0]);
set(gca, 'Position', [0.1 0.1 0.85 0.85]);
set(gcf, 'PaperPositionMode', 'auto');
print('C:\Users\Lenovo\Desktop\graduate\undergraduate-thesis\images\collaboration', '-dpng', '-r300')
