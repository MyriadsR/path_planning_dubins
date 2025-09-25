clear
a = importdata("cross_point.txt");
dist = sqrt((a(:,1) - a(:,4)).^2 + (a(:,2) - a(:,5)).^2);
result1 = importdata("../../collaboration/bin/output_elongation1.txt");
result2 = importdata("../../collaboration/bin/output_elongation2.txt");

plot(result1(:,1), result1(:,2), 'LineWidth', 3)
hold on
plot(result2(:,1), result2(:,2), 'LineWidth', 3)
hold on

plot(a(:,1), a(:,2), 'k*')
hold on
plot(a(:,4), a(:,5), 'k*')
axis equal