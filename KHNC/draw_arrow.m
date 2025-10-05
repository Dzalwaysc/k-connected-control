function draw_arrow(start_pos, end_pos, radius)
% 计算箭头的长度和宽度
% arrow_len = 2;
% arrow_width = 1.5;
arrow_len = 4;
arrow_width = 3;

% 计算箭头的起始和结束坐标
x1 = start_pos(1); y1 = start_pos(2);
x2 = end_pos(1); y2 = end_pos(2);

% 计算起始点和结束点沿着指向线缩进半径
angle_start = atan2(y2 - y1, x2 - x1);
arrow_start = [x1 + radius * cos(angle_start), y1 + radius * sin(angle_start)];

angle_end = atan2(y1 - y2, x1 - x2);
arrow_end = [x2 + radius * cos(angle_end), y2 + radius * sin(angle_end)];

% 计算箭头的方向
distance = sqrt((arrow_end(1) - arrow_start(1))^2 + (arrow_end(2) - arrow_start(2))^2);

x = arrow_end(1) - arrow_start(1);
y = arrow_end(2) - arrow_start(2);
Sita =  AxisSitaConfirm(x,y,1);

Point4=[0 0];Point5=[0 0];Point3=[0 0];

Point4(1) = arrow_start(1) + (distance - arrow_len) * cos(Sita);
Point4(2) = arrow_start(2) + (distance - arrow_len) * sin(Sita);

Point3(1) = Point4(1) + arrow_width * sin(Sita);
Point3(2) = Point4(2) - arrow_width * cos(Sita);

Point5(1) = Point4(1) - arrow_width * sin(Sita);
Point5(2) = Point4(2) + arrow_width * cos(Sita);
dot=zeros(6,2);
dot(1,1)=arrow_start(1);  dot(1,2)=arrow_start(2);
dot(2,1) = Point4(1);  dot(2,2) = Point4(2);
dot(3,1) = Point3(1);  dot(3,2) = Point3(2);
dot(4,1) = arrow_end(1);  dot(4,2) = arrow_end(2);
dot(5,1)=Point5(1);  dot(5,2)=Point5(2);
dot(6,1)=Point4(1);  dot(6,2)=Point4(2);
plot(dot(:,1),dot(:,2),'black');
fill(dot(:,1),dot(:,2),'black');
end