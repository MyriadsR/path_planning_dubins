clear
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

%% 绘制动图

% 假设你有三组数据，每组是 Nx2 矩阵：列1为x，列2为y

result1 = importdata("OB11.mat");
result2 = importdata("OB12.mat");
result3 = importdata("OB13.mat");

allResults = {result1, result2, result3};
groupCount = numel(allResults);

% 颜色自动分配
% colors = lines(groupCount);

% 找出每组长度，确定最大帧数
lens = cellfun(@(d) size(d,1), allResults);
maxLen = max(lens);

% 控制最大帧数（以防过慢）
maxFrames = 200;
step = max(1, floor(maxLen / maxFrames));

% GIF 文件名
filename = 'multi_group_animation.gif';

% 设置图形窗口
% figure;
set(gcf, 'Position', [100, 100, 800, 600]);

% 初始化线和点的句柄数组
hLines = gobjects(groupCount, 1);
hPoints = gobjects(groupCount, 1);

% 计算坐标轴范围
allX = []; allY = [];
for i = 1:groupCount
    allX = [allX; allResults{i}(:,1)];
    allY = [allY; allResults{i}(:,2)];
end
xlim([min(allX), max(allX)]);
ylim([min(allY), max(allY)]);
xlabel('X轴'); ylabel('Y轴'); grid on;
axis equal

% 创建绘图对象
hold on;
for i = 1:groupCount
    switch i
        case 1 
            color = 'r';
        case 2 
            color = 'b';
        case 3 
            color = 'g';
        case 4 
            color = 'k';
        case 5 
            color = 'c';
        case 6 
            color = 'm';
    end
    hLines(i) = plot(NaN, NaN, '-', 'Color', color, 'LineWidth', 1.5);
%     hPoints(i) = plot(NaN, NaN, 'o', 'MarkerSize', 6, 'MarkerFaceColor', colors(i,:), 'Color', colors(i,:));
    hPoints(i) = plot(NaN, NaN, 'o', 'MarkerSize', 6, 'MarkerFaceColor', color, 'Color', color);
end

% 图例
legendStrings = arrayfun(@(i) sprintf('UAV %d', i), 1:groupCount, 'UniformOutput', false);
legend(legendStrings);

% 添加时间标签对象（右上角）
timeLabel = text(max(allX), max(allY), '', 'FontSize', 12, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'top');

% 动画循环
for i = 1:step:maxLen
    for j = 1:groupCount
        data = allResults{j};
        len = size(data,1);
        idx = min(i, len);
        xj = data(:,1);
        yj = data(:,2);
        set(hLines(j), 'XData', xj(1:idx), 'YData', yj(1:idx));
        set(hPoints(j), 'XData', xj(idx), 'YData', yj(idx));
    end
    
    % 时间标签更新（你可以替换成真实时间）
    timeLabel.String = sprintf('时间: t = %d', i);

    % 更新标题
    title(sprintf('多固定翼无人机时间协同路径 (帧: %d/%d)', i, maxLen));
    drawnow limitrate;

    % 捕获帧并写入GIF
    frame = getframe(gcf);
    im = frame2im(frame);
    [imind, cm] = rgb2ind(im, 256);
    if i == 1
        imwrite(imind, cm, filename, 'gif', 'Loopcount', inf, 'DelayTime', 0.02);
    else
        imwrite(imind, cm, filename, 'gif', 'WriteMode', 'append', 'DelayTime', 0.02);
    end
end

disp('GIF 动画生成完毕！');
