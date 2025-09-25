%% 绘制dubins路径增长
clear
result1 = importdata('output.txt');
% result = importdata('output_elongation.txt');

plot(result1(:,1), result1(:,2), 'b.')
% hold on
% plot(result(:,1), result(:,2), 'r.')
axis equal

n = size(result1, 1);
m = zeros(n - 1, 2);
for i = 1:n-1
    m(i, 1) = result1(i + 1, 1) - result1(i, 1);
    m(i, 2) = result1(i + 1, 2) - result1(i, 2);
end

length = sum(sqrt(sum(m.^2, 2)))

%% 绘制rrt+dubins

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
%     STR = sprintf('output_rrt_dubins%d.txt', j-1);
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
% hold on

%% 随机障碍物
clear
obs = importdata("../../sample_planning/bin/obs.txt");

for i = 1:3
    plot(obs((i-1) * 5 + 1: (i-1) * 5 + 5, 1), obs((i-1) * 5 + 1: (i-1) * 5 + 5, 2));
    hold on
end
hold on

for j = 1:1:1

    STR = sprintf('output_rrt_dubins%d.txt', j-1);
    STR1 = sprintf('output_reverse%d.txt', j-1);
    result = importdata(STR);
    result1 = importdata(STR1);
    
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

    plot(result(:,1), result(:,2), color, 'LineWidth', 3)
    hold on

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

    
    plot(result1(:,1), result1(:,2), color, 'MarkerSize', 20)
    hold on
    axis equal

    n = size(result, 1);
    m = zeros(n - 1, 2);
    for i = 1:n-1
        m(i, 1) = result(i + 1, 1) - result(i, 1);
        m(i, 2) = result(i + 1, 2) - result(i, 2);
    end

    length_g = sqrt(sum(m.^2, 2));
    length = sum(length_g)
end
