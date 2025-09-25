clc; clear; close all;

% 定义起点和终点
Start = [0.0, 0.0, pi/2];   % (x, y, 方向)
Goal = [100.0, 100.0, 0];   % (x, y, 方向)

% 读取路径数据
LSR = importdata("LSR.mat");
RSL = importdata("RSL.mat");
RSR = importdata("RSR.mat");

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
title('无障碍物环境');

% 设置边框
xlim([min(x_start, x_goal) - 20, max(x_start, x_goal) + 20]);
ylim([min(y_start, y_goal) - 20, max(y_start, y_goal) + 20]);
box on;

% 绘制起点和终点
plot(x_start, y_start, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k');
plot(x_goal, y_goal, 'ko', 'MarkerSize', 10, 'MarkerFaceColor', 'k');

% % 绘制路径
h1 = plot(LSR(:,1), LSR(:,2), 'b:','LineWidth', 2);
h2 = plot(RSL(:,1), RSL(:,2), 'r--','LineWidth', 2);
h3 = plot(RSR(:,1), RSR(:,2), 'k-','LineWidth', 2);

% 添加箭头表示方向
quiver(x_start, y_start, cos(theta_start), sin(theta_start), arrow_length, 'k', 'LineWidth', 2, 'MaxHeadSize', 2);
quiver(x_goal, y_goal, cos(theta_goal), sin(theta_goal), arrow_length, 'k', 'LineWidth', 2, 'MaxHeadSize', 2);

% 添加文字标签
text(x_start + 5, y_start - 5, 'Start', 'FontSize', 12, 'Color', 'k');
text(x_goal + 5, y_goal - 5, 'Goal', 'FontSize', 12, 'Color', 'k');

% 仅为 h1 和 h2 添加图例
legend([h1, h2, h3], {'LSR', 'RSL', 'RSR'}, 'Location', 'southeast');
hold off;

% axis tight; 
set(gca, 'LooseInset', [0,0,0,0]);
set(gca, 'Position', [0.1 0.1 0.85 0.85]);
set(gcf, 'PaperPositionMode', 'auto');
print('C:\Users\Lenovo\Desktop\graduate\undergraduate-thesis\images\无障碍环境规划', '-dpng', '-r300')
