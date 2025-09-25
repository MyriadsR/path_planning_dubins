d1 = [0.0, 0.0; 5.0, 0.0; 10.0 8.0; 5.0, 5.0; 0.0, 5.0; 0.0, 0.0];
d2 = [15.0, 0.0; 20.0, 0.0; 20.0, 4.0; 15.0, 4.0; 15.0, 0.0];
plot(d1(:,1), d1(:,2))
hold on
plot(d2(:,1), d2(:,2))
xlim([-10 10])
ylim([-10 10])
hold on

% 定义圆的半径
r = 2;
x = 13;
y = 2;
exp = 2;
% 定义角度范围
theta = linspace(pi/4, 3*pi/2, 100);
mid_theta = (pi/4 + 3*pi/2) / 2;
mid_x = x + r * cos(mid_theta);
mid_y = y + r * sin(mid_theta);

% 计算平移后的圆心坐标       
vec(1,1) = mid_x - x;
vec(1,2) = mid_y - y;
magnitude = sqrt(vec(1,1)^2 + vec(1,2)^2); 
vec(1,1) = vec(1,1) / magnitude;
vec(1,2) = vec(1,2) / magnitude;
inner_point_x = x - vec(1,1) * exp;
inner_point_y = y - vec(1,2) * exp;
out_point_x = x + vec(1,1) * exp;
out_point_y = y + vec(1,2) * exp;

% theta1 = pi/3:0.1:2*pi;
% theta2 = 0:0.1:pi/4;
% theta = [theta1, theta2];

% n = size(theta);
% r = repmat(r, n);
% 计算圆上点的坐标
x1 = x + r * cos(theta);
y1 = y + r * sin(theta);

x2 = inner_point_x + r * cos(theta);
y2 = inner_point_y + r * sin(theta);

x3 = out_point_x + r * cos(theta);
y3 = out_point_y + r * sin(theta);
% 绘制圆形
plot(x1, y1);
hold on
plot(x2, y2);
hold on
plot(x3, y3);
axis equal