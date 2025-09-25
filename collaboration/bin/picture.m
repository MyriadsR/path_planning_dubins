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
%% 绘制未增长之前的路径
% for j = 1:1:6
% 
%     STR = sprintf('output%d.txt', j-1);
%     result = importdata(STR);
%     
%     % 保存数据为.mat
%     file_name = sprintf('BB%d.mat', j);
%     save(file_name,"result")
% 
%     final = 248;
%     switch j
%         case 1 
%             current = plot(result(final,1), result(final,2), 'r*', 'MarkerSize', 10, 'LineWidth', 1);
%             h1 = plot(result(1:final,1), result(1:final,2),'r-', 'LineWidth', 3);
%             hold on
%         case 2 
%             current = plot(result(final,1), result(final,2), 'b*', 'MarkerSize', 10, 'LineWidth', 1);
%             h2 = plot(result(1:final,1), result(1:final,2), 'b-', 'LineWidth', 3);
%             hold on
%         case 3 
%             current = plot(result(final,1), result(final,2), 'g*', 'MarkerSize', 10, 'LineWidth', 1);
%             h3 = plot(result(1:final,1), result(1:final,2), 'g-', 'LineWidth', 3);
%             hold on
%         case 4 
%             current = plot(result(final,1), result(final,2), 'k*', 'MarkerSize', 10, 'LineWidth', 1);
%             h4 = plot(result(1:final,1), result(1:final,2), 'k-', 'LineWidth', 3);
%             hold on
%         case 5 
%             current = plot(result(final,1), result(final,2), 'c*', 'MarkerSize', 10, 'LineWidth', 1);
%             h5 = plot(result(1:final,1), result(1:final,2), 'c-', 'LineWidth', 3);
%             hold on
%         case 6 
%             current = plot(result(final,1), result(final,2), 'm*', 'MarkerSize', 10, 'LineWidth', 1);
%             h6 = plot(result(1:final,1), result(1:final,2), 'm-', 'LineWidth', 3);
%             hold on
%     end
%     axis equal
%     
%     n = size(result, 1);
%     m = zeros(n - 1, 2);
%     for i = 1:n-1
%         m(i, 1) = result(i + 1, 1) - result(i, 1);
%         m(i, 2) = result(i + 1, 2) - result(i, 2);
%     end
% 
%     length = sum(sqrt(sum(m.^2, 2)))
% end
% % legend([h1, h2, h3, h4, h5, h6],'x1','x2','x3','x4','x5','x6')
% legend([h1, h2, h3, h4, h5, h6, h8, h7, current], ...
%     'x1','x2','x3','x4','x5','x6','Start','Goal','Current','Location', 'southwest')
% hold on
% xlabel('\eta')
% ylabel('\zeta')
% xlim([-7 5])
% ylim([-5 5])
% 
% % axis tight; 
% set(gca, 'LooseInset', [0,0,0,0]);
% set(gca, 'Position', [0.1 0.1 0.85 0.85]);
% set(gcf, 'PaperPositionMode', 'auto');
% print('C:\Users\Lenovo\Desktop\graduate\undergraduate-thesis\images\caseA574', '-dpng', '-r300')
%% 绘制增长之后的路径
for j = 1:1:6

    STR = sprintf('output_elongation%d.txt', j-1);
%     STR = sprintf('rrt_elongation%d.txt', j-1);
    result = importdata(STR);
    
    % 保存数据为.mat
    file_name = sprintf('BA%d.mat', j);
    save(file_name,"result")

    final = 866;
    switch j
        case 1 
            current = plot(result(final,1), result(final,2), 'r*', 'MarkerSize', 10, 'LineWidth', 1);
            h1 = plot(result(1:final,1), result(1:final,2),'r-', 'LineWidth', 3);
            hold on
        case 2 
            current = plot(result(final,1), result(final,2), 'b*', 'MarkerSize', 10, 'LineWidth', 1);
            h2 = plot(result(1:final,1), result(1:final,2), 'b-', 'LineWidth', 3);
            hold on
        case 3 
            current = plot(result(final,1), result(final,2), 'g*', 'MarkerSize', 10, 'LineWidth', 1);
            h3 = plot(result(1:final,1), result(1:final,2), 'g-', 'LineWidth', 3);
            hold on
        case 4 
            current = plot(result(final,1), result(final,2), 'k*', 'MarkerSize', 10, 'LineWidth', 1);
            h4 = plot(result(1:final,1), result(1:final,2), 'k-', 'LineWidth', 3);
            hold on
        case 5 
            current = plot(result(final,1), result(final,2), 'c*', 'MarkerSize', 10, 'LineWidth', 1);
            h5 = plot(result(1:final,1), result(1:final,2), 'c-', 'LineWidth', 3);
            hold on
        case 6 
            current = plot(result(final,1), result(final,2), 'm*', 'MarkerSize', 10, 'LineWidth', 1);
            h6 = plot(result(1:final,1), result(1:final,2), 'm-', 'LineWidth', 3);
            hold on
    end
    axis equal

    n = size(result, 1);
    m = zeros(n - 1, 2);
    for i = 1:n-1
        m(i, 1) = result(i + 1, 1) - result(i, 1);
        m(i, 2) = result(i + 1, 2) - result(i, 2);
    end

    length = sum(sqrt(sum(m.^2, 2)))
end

% legend([h1, h2, h3, h4, h5, h6, h8, current], ...
%     'x1','x2','x3','x4','x5','x6','Start','Current', 'Location', 'southwest')
legend([h1, h2, h3, h4, h5, h6, h8, h7, current], ...
    'x1','x2','x3','x4','x5','x6','Start','Goal','Current','Location', 'southwest')
hold on
xlabel('\eta')
ylabel('\zeta')
xlim([-7 5])
ylim([-5 6.5])

% axis tight; 
% set(gca, 'LooseInset', [0,0,0,0]);
% set(gca, 'Position', [0.1 0.1 0.85 0.85]);
% set(gcf, 'PaperPositionMode', 'auto');
% print('C:\Users\Lenovo\Desktop\graduate\undergraduate-thesis\images\caseAT976', '-dpng', '-r300')

%% 绘制rrt+dubins增长

% case B
% clear
% d1 = [10.0, 10.0; 20.0, 10.0; 20.0, 20.0; 10.0, 20.0; 10.0, 10.0];
% d2 = [20.0, 30.0; 40.0, 30.0; 40.0, 50.0; 20.0, 50.0; 20.0, 30.0];
% d3 = [60.0, 20.0; 90.0, 20.0; 90.0, 30.0; 60.0, 30.0; 60.0, 20.0];
% d4 = [50.0, 40.0; 60.0, 40.0; 60.0, 50.0; 50.0, 50.0; 50.0, 40.0];
% d5 = [20.0, 70.0; 30.0, 70.0; 45.0, 80.0; 30.0, 90.0; 20.0, 90.0; 20.0 70.0];
% d6 = [65.0, 60.0; 70.0, 60.0; 70.0, 85.0; 65.0, 85.0; 65.0, 60.0];
% d7 = [75.0, 40.0; 85.0, 40.0; 80.0, 55.0; 75.0, 40.0];
% d8 = [80.0, 80.0; 85.0, 80.0; 83.0, 70.0; 80.0, 80.0];
% d9 = [30.0, 15.0; 45.0, 15.0; 30.0, 20.0; 30.0, 15.0];
% d10 = [45.0, 55.0; 55.0, 60.0; 40.0, 65.0; 45.0, 55.0];
% d11 = [50.0, 70.0; 60.0, 70.0; 50.0, 85.0; 50.0, 70.0];
% d12 = [45.0, 90.0; 60.0, 90.0; 60.0, 95.0; 45.0, 95.0; 45.0, 90.0];
% d13 = [40.0, 20.0; 55.0, 25.0; 50.0, 35.0; 40.0, 20.0];
% d14 = [25.0, 55.0; 35.0, 60.0; 25.0, 65.0; 25.0, 55.0];
% 
% % plot(result(:,1), result(:,2), 'b.')
% % plot(result(:,1), result(:,2), 'r.')
% % plot(result(:,1), result(:,2), 'y.')
% % plot(result(:,1), result(:,2), 'c.')
% % plot(result(:,1), result(:,2), 'g.')
% % plot(result(:,1), result(:,2), 'm.')
% % hold on
% plot(d1(:,1), d1(:,2), 'k')
% hold on
% plot(d2(:,1), d2(:,2), 'k')
% hold on
% plot(d3(:,1), d3(:,2), 'k')
% hold on
% plot(d4(:,1), d4(:,2), 'k')
% hold on
% plot(d5(:,1), d5(:,2), 'k')
% hold on
% plot(d6(:,1), d6(:,2), 'k')
% hold on
% plot(d7(:,1), d7(:,2), 'k')
% hold on
% plot(d8(:,1), d8(:,2), 'k')
% hold on
% plot(d9(:,1), d9(:,2), 'k')
% hold on
% plot(d10(:,1), d10(:,2), 'k')
% hold on
% plot(d11(:,1), d11(:,2), 'k')
% hold on
% plot(d12(:,1), d12(:,2), 'k')
% hold on
% plot(d13(:,1), d13(:,2), 'k')
% hold on
% plot(d14(:,1), d14(:,2), 'k')
% 
% for j = 1:1:6
% 
%     STR = sprintf('rrt_elongation%d.txt', j-1);
%     result = importdata(STR);
%     
%     switch j
%         case 1 
%             color = 'b.';
%         case 2 
%             color = 'r.';
%         case 3 
%             color = 'y.';
%         case 4 
%             color = 'c.';
%         case 5 
%             color = 'g.';
%         case 6 
%             color = 'm.';
%     end
% 
%     plot(result(:,1), result(:,2), color, 'LineWidth', 3)
%     hold on
%     axis equal
% 
%     n = size(result, 1);
%     m = zeros(n - 1, 2);
%     for i = 1:n-1
%         m(i, 1) = result(i + 1, 1) - result(i, 1);
%         m(i, 2) = result(i + 1, 2) - result(i, 2);
%     end
% 
%     length_g = sqrt(sum(m.^2, 2));
%     length = sum(length_g)
% end
% 
% xlim([0 100])
% ylim([0 100])
% axis equal

% case C
% clear
% % circle1
% x1 = 30;
% y1 = 20;
% r1 = 5;
% rectangle('Position',[x1-r1,y1-r1,2*r1,2*r1],'Curvature',[1,1],'EdgeColor','k')
% hold on
% 
% % circle2
% x2 = 40;
% y2 = 70;
% r2 = 10;
% rectangle('Position',[x2-r2,y2-r2,2*r2,2*r2],'Curvature',[1,1],'EdgeColor','k')
% hold on
% 
% % circle3
% x3 = 80;
% y3 = 40;
% r3 = 10;
% rectangle('Position',[x3-r3,y3-r3,2*r3,2*r3],'Curvature',[1,1],'EdgeColor','k')
% axis equal
% hold on
% 
% % circle4
% x4 = 40;
% y4 = 45;
% r4 = 5;
% rectangle('Position',[x4-r4,y4-r4,2*r4,2*r4],'Curvature',[1,1],'EdgeColor','k')
% axis equal
% hold on
% 
% % circle5
% x5 = 10;
% y5 = 55;
% r5 = 5;
% rectangle('Position',[x5-r5,y5-r5,2*r5,2*r5],'Curvature',[1,1],'EdgeColor','k')
% axis equal
% xlim([0 100])
% ylim([0 100])
% grid on

%% 随机障碍物

% clear
% obs = importdata("../../sample_planning/bin/obs.txt");
% 
% for i = 1:6
%     plot(obs((i-1) * 5 + 1: (i-1) * 5 + 5, 1), obs((i-1) * 5 + 1: (i-1) * 5 + 5, 2));
%     hold on
% end
% hold on
% 
% for j = 1:1:1
% 
%     STR = sprintf('rrt_elongation%d.txt', j-1);
%     result = importdata(STR);
%     
%     switch j
%         case 1 
%             color = 'k.';
%         case 2 
%             color = 'r.';
%         case 3 
%             color = 'g.';
%         case 4 
%             color = 'y.';
%         case 5 
%             color = 'c.';
%         case 6 
%             color = 'm.';
%     end
% 
%     plot(result(:,1), result(:,2), color, 'LineWidth', 3)
%     hold on
%     axis equal
% 
%     n = size(result, 1);
%     m = zeros(n - 1, 2);
%     for i = 1:n-1
%         m(i, 1) = result(i + 1, 1) - result(i, 1);
%         m(i, 2) = result(i + 1, 2) - result(i, 2);
%     end
% 
%     length_g = sqrt(sum(m.^2, 2));
%     length = sum(length_g)
% end
