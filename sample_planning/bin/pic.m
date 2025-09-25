clear
figure(1)
obs = importdata("obs.txt");

for i = 1:6
    plot(obs((i-1) * 5 + 1: (i-1) * 5 + 5, 1), obs((i-1) * 5 + 1: (i-1) * 5 + 5, 2));
    hold on
end

xlim([0 100])
ylim([0 100])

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
% xlim([0 100])
% ylim([0 100])
% hold on
% 
% % circle4
% x4 = 40;
% y4 = 45;
% r4 = 5;
% rectangle('Position',[x4-r4,y4-r4,2*r4,2*r4],'Curvature',[1,1],'EdgeColor','k')
% axis equal
% xlim([0 100])
% ylim([0 100])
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
% hold on
% 
% % circle6
% x5 = 10;
% y5 = 55;
% r5 = 5;
% rectangle('Position',[x5-r5,y5-r5,2*r5,2*r5],'Curvature',[1,1],'EdgeColor','k')
% axis equal
% xlim([0 100])
% ylim([0 100])
% grid on