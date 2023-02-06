clear all;
close all;
% 
% figure(1)
% 
% hold on;
% mksize = 10.0;
% mksize2 = 3.5;
% 
% xy = [5 -2 -3; 1 2 3];
% %x=[74.3 74];
% %y=[42.6 40.7];
% %X = 74.1:0.01:74.3;
% diff_x = diff(xy(1,:));
% diff_y = diff(xy(2,:));
% t_ = [0,cumsum(sqrt(diff_x.^2 + diff_y.^2))];
% 
% f = cscvn(xy);
% %X=74.15;
% Y=[];
% for i=1:length(t_)-1
%     Y = [Y fnval(f, linspace(t_(i),t_(i+1), 4))];
%     %[t_(i):0.1:t_(i+1)])];
% end
% plot(xy(1,:),xy(2,:), 'r*-');
% hold on;
% plot(Y(1,:),Y(2,:), 'bo');
% hold on;
% %fnplt(f);

%return;

figure
x = [5 -2];
y = [1 2];
plot(x,y,'bo-')
t = [0,cumsum(sqrt(diff(x).^2 + diff(y).^2))];
x_t = pchip(t,x);
y_t = pchip(t,y);
tp = linspace(t(1),t(2),4);
hold on
xp = ppval(x_t,tp);
yp = ppval(y_t,tp);
plot(xp(2:3),yp(2:3),'ro')
C = [4,4];
return
PTX = [];
PTY = [];

for k = 1:length(x)-1
    tn = linspace(t(k),t(k+1));
    P = interparc(C(k),ppval(x_t,tn),ppval(y_t,tn),'spline');
    PTX = [PTX;P(:,1)];
    PTY = [PTY;P(:,2)];
end
%PTX(cumsum(C)) = [];
%PTY(cumsum(C)) = [];
plot(PTX,PTY,'*k')

% 
% figure(1)
% 
% hold on;
% mksize = 10.0;
% mksize2 = 3.5;
% 
% xy = [25 -2 -3; 1 1 1];
% x=[74.3 74];
% y=[42.6 40.7];
% X = 74.1:0.01:74.3;
% csape(x,y);
% f = cscvn(xy);
% X=74.15;
% Y = fnval(f, [0:0.1:5]);
% plot(xy(1,:),xy(2,:), 'ro');
% hold on;
% plot(Y(1,:),Y(2,:), 'bo');
% hold on;
% fnplt(f);
% 
% return;
% for j=1:1:size(tree,1)
%     parent = tree(j, 5);
%     if(parent~=-1)
%         [B_x, B_y] = smooth(tree, parent, tree(j, 1), tree(j, 2));
%         X = min(B_x):0.1:max(B_x);
%         Y = spline(B_x, B_y, X);
%         if size(B_x,2) == 0
%             continue
%         end
%         plot(X,Y,'r-','LineWidth', 2);
%         hold on;
%         plot(B_x,B_y,'ro','Markersize', mksize);
%         hold on;
%     end
% end
% 
% %mesh(x,y,z,z,'FaceAlpha','1.0','LineStyle','none','FaceColor','interp');
% grid on;
% %xlim([0 1.5*4]);
% %ylim([0 1.5*4]);
% set(gca, 'DataAspectRatio',[2 2 1]);
% set(0,'DefaultAxesLinewidth',2); 
% set(0,'DefaultLineLinewidth',2); 
