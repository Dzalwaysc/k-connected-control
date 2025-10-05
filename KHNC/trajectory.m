function [stack_delta, detar] = trajectory(t,etar)

%% 期望轨迹
% 期望轨迹等于delta+etar
% 比如这里，1号艇的期望轨迹是[2; 0; 0] + [0.6*t; 10; 0];

% [z11 z22 z33] * eta
% delta={[25*sin(t/50);25*cos(t/50);0];
%        [10;20;0];[10;-20;0]}; 

% delta = {[25*sin(t/50);         25*cos(t/50);            0];
%          [25*sin(t/50+2*pi/3);  25*cos(t/50+2*pi/3);     0];
%          [25*sin(t/50+4*pi/3);  25*cos(t/50+4*pi/3);     0]};
% etar = [0.6*t; 10; 0];
% detar = [0.6; 0; 0];

%直线

% stack_delta = {[30; 30; 0];[30; 20; 0];
%          [30; -30; 0]; [30; -20; 0]; [-30; 30; 0];[-30; 20; 0];[-30; -30; 0];
%          [-30; -20; 0]; [0; 0; 0]; [0; 0; 0]};
stack_delta = {[0; 0; 0]; [0; 0; 0]; [0; 0; 0]; [0; 0; 0]; [0; 0; 0]; 
               [0; 0; 0]; [0; 0; 0]; [0; 0; 0]; [0; 0; 0]; [0; 0; 0]};
% if t <= 100
%     vene = [6; 0; 0];
% else
%     vene = [4; 0; 2*pi/180];
% 
% end
vene = [3; 0; 5*cos(t/5)*pi/180];
vene = [2; 0; 2*cos(t/5)*pi/180];
phi = etar(3);
Rphi = [cos(phi) -sin(phi) 0; sin(phi) cos(phi) 0; 0 0 1];
detar = Rphi *vene;

%% 顺圆弧
% ori_fai = -mod(t/20,2*pi);
% etar_fai = ori_fai-pi/2;
%% 逆圆弧
% ship_fai = (Atan2(100,0,-30,-30)+Atan2(100,0,-40,30)+Atan2(100,0,20,20))/3;%寻找3个船平均最近切入点
% ori_fai = mod(ship_fai+t/20,2*pi);  % 从改切入点开始旋转跟踪
% etar_fai = ori_fai+pi/2;            % 船舶期望艏向
% if (etar_fai > pi)
%     etar_fai = etar_fai - 2*pi;
% end
% if (etar_fai <= -pi)
%     etar_fai = etar_fai + 2*pi;
% end
% stack_delta = {[25*sin(t/20);         25*cos(t/20);            0];
%                [25*sin(t/20+2*pi/3);  25*cos(t/20+2*pi/3);     0];
%                [25*sin(t/20+4*pi/3);  25*cos(t/20+4*pi/3);     0]};
% 
% etar  = [100+80*cos(ori_fai); 80*sin(ori_fai); etar_fai];
% detar = [-4*sin(ori_fai); 4*cos(ori_fai);     1/20];

%% 顺圆弧
% detar = [4*sin(ori_fai); -4*cos(ori_fai);     1/20];
