clear
%% 绘制终点箭头和点，以及三角形
goal = [sqrt(3), 0, 0;
        0, 1, 0;
        -sqrt(3), 2, 0;
        -sqrt(3), 0, 0;
        -sqrt(3), -2, 0;
        0, -1, 0];

triangle = [sqrt(3), 0, 0;
        0, 1, 0;
        -sqrt(3), 2, 0;
        -sqrt(3), -2, 0;
        0, -1, 0;
        sqrt(3), 0, 0];

for j = 1:6
    switch j
        case 1 
            color = 'r.';
        case 2 
            color = 'b.';
        case 3 
            color = 'g.';
        case 4 
            color = 'k.';
        case 5 
            color = 'c.';
        case 6 
            color = 'm.';
    end
    h7 = plot(goal(j,1), goal(j,2), color, 'MarkerSize', 30);
    hold on
end

plot(triangle(:,1), triangle(:,2), 'Color', [0.7451, 0.7451, 0.7451], 'LineWidth', 2)
hold on
u = repmat(cos(goal(1,3)), [6, 1]);
v = repmat(sin(goal(1,3)), [6, 1]);
quiver(goal(:,1), goal(:,2), u, v, 0.3, 'k', 'LineWidth', 1);
hold on
%% 绘制起点箭头和点

% caseA
% start = [3.5313, -0.8619, 0.5305;
%         1.2238, 0.9698, 4.8689;
%         -3.5775, 1.3472, 1.6328;
%         1.6878, 0.9028, 2.5119;
%         2.9336, 0.0854, 5.4582;
%         1.1577, -0.0281, 5.1353];

% caseB
start = [4.3627, -1.0457, 6.0141;
        -2.3376, 0.2700, 0.2919;
        2.1806, 3.3248, 5.0283;
        -0.8038, 3.4410, 0.8915;
        -4.5537, -1.3816, 2.6500;
        1.5350, -0.2869, 5.7537];

% caseC
% start = [1.8829, 4.4956, 0.7477;
%         -0.9264, 0.0596, 3.1313;
%         -3.1202, 1.1104, 6.0302;
%         -4.4641, 1.4021, 0.5136;
%         1.6253, -3.9714, 3.9600;
%         -0.7889, -2.7028, 1.4063];

for j = 1:6
    switch j
        case 1 
            color = 'ro';
        case 2 
            color = 'bo';
        case 3 
            color = 'go';
        case 4 
            color = 'ko';
        case 5 
            color = 'co';
        case 6 
            color = 'mo';
    end
    h8 = plot(start(j,1), start(j,2), color, 'MarkerSize', 8, 'LineWidth', 2);
    hold on
end
u1 = zeros(6,1);
v1 = zeros(6,1);
for i = 1:6
    u1(i) = cos(start(i, 3));
    v1(i) = sin(start(i, 3));
end
quiver(start(:,1), start(:,2), u1, v1, 0.2, 'k', 'LineWidth', 1);
hold on

%% 绘制动图

% 假设你有三组数据，每组是 Nx2 矩阵：列1为x，列2为y
% result1 = importdata("AA1.mat");
% result2 = importdata("AA2.mat");
% result3 = importdata("AA3.mat");
% result4 = importdata("AA4.mat");
% result5 = importdata("AA5.mat");
% result6 = importdata("AA6.mat");

result1 = importdata("BA1.mat");
result2 = importdata("BA2.mat");
result3 = importdata("BA3.mat");
result4 = importdata("BA4.mat");
result5 = importdata("BA5.mat");
result6 = importdata("BA6.mat");

allResults = {result1, result2, result3, result4, result5, result6};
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
