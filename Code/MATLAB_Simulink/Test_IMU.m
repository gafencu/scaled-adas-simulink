function Test_IMU(durationS)
% Attitude/heading display for /bno055/imu (ROS frame x forward, y left, z up; heading shown clockwise-positive).
if nargin < 1 || isempty(durationS), durationS = inf; end
node = ros2node('/imu_test', 0);
sub  = ros2subscriber(node, '/bno055/imu', 'sensor_msgs/Imu', ...
    'Reliability','besteffort','Durability','volatile','Depth',1);

fig = figure('Name','IMU instruments (/bno055/imu)','NumberTitle','off', ...
    'Position',[40 80 1450 560],'Color',[.12 .12 .14]);
setappdata(fig,'yaw0',0); setappdata(fig,'zeroReq',true);
uicontrol(fig,'Style','pushbutton','String','Zero yaw','FontSize',11, ...
    'Units','normalized','Position',[0.405 0.03 0.08 0.07], ...
    'Callback',@(~,~) setappdata(fig,'zeroReq',true));
K = 0.025;                                    % horizon shift per degree of pitch
th = linspace(0,2*pi,240);

axA = axes(fig,'Position',[0.01 0.12 0.36 0.84]); hold(axA,'on'); axis(axA,'equal','off');
axis(axA,[-1.25 1.25 -1.25 1.25]);
gA = hgtransform('Parent',axA);
patch(axA,[-4 4 4 -4],[0 0 4 4],[.25 .55 .9],'EdgeColor','none','Parent',gA);
patch(axA,[-4 4 4 -4],[-4 -4 0 0],[.55 .35 .15],'EdgeColor','none','Parent',gA);
plot(axA,[-4 4],[0 0],'w-','LineWidth',2.5,'Parent',gA);
for p = [-30 -20 -15 -10 -5 5 10 15 20 30]
    w = 0.18 + 0.12*(mod(p,10)==0);  y = p*K;
    plot(axA,[-w w],[y y],'w-','LineWidth',1.5,'Parent',gA);
    if mod(p,10)==0
        text(axA,-w-0.04,y,sprintf('%d',abs(p)),'Color','w','FontSize',9,'HorizontalAlignment','right','Parent',gA);
        text(axA, w+0.04,y,sprintf('%d',abs(p)),'Color','w','FontSize',9,'Parent',gA);
    end
end
ringX = [2.2*cos(th) fliplr(1.0*cos(th))]; ringY = [2.2*sin(th) fliplr(1.0*sin(th))];
patch(axA,ringX,ringY,[.18 .18 .2],'EdgeColor','none');
plot(axA,cos(th),sin(th),'Color',[.5 .5 .55],'LineWidth',2);
for b = [-60 -45 -30 -20 -10 0 10 20 30 45 60]
    a = deg2rad(90+b); r1 = 1.0; r2 = 1.0 + 0.06 + 0.06*(mod(b,30)==0);
    plot(axA,[r1 r2]*cos(a),[r1 r2]*sin(a),'w-','LineWidth',2);
end
patch(axA,[0 -0.06 0.06],[1.0 1.1 1.1],[1 .6 0],'EdgeColor','none');
gB = hgtransform('Parent',axA);
patch(axA,[0 -0.05 0.05],[0.99 0.90 0.90],'w','EdgeColor','none','Parent',gB);
plot(axA,[-0.55 -0.2 -0.1 0 0.1 0.2 0.55],[0 0 -0.08 0 -0.08 0 0],'-','Color',[1 .6 0],'LineWidth',5);
plot(axA,0,0,'o','MarkerSize',6,'MarkerFaceColor',[1 .6 0],'MarkerEdgeColor','none');
tA = text(axA,0,-1.2,'','Color','w','FontSize',13,'FontWeight','bold','HorizontalAlignment','center');
text(axA,0,1.22,'ATTITUDE','Color',[.8 .8 .8],'FontSize',10,'HorizontalAlignment','center');

axH = axes(fig,'Position',[0.34 0.12 0.21 0.84]); hold(axH,'on'); axis(axH,'equal','off');
axis(axH,[-1.25 1.25 -1.25 1.25]);
patch(axH,1.05*cos(th),1.05*sin(th),[.08 .08 .09],'EdgeColor',[.5 .5 .55],'LineWidth',2);
gH = hgtransform('Parent',axH);
for h = 0:5:355
    a = deg2rad(90 - h); r2 = 0.98; r1 = r2 - (0.06 + 0.06*(mod(h,10)==0) + 0.04*(mod(h,30)==0));
    plot(axH,[r1 r2]*cos(a),[r1 r2]*sin(a),'w-','LineWidth',1+(mod(h,30)==0),'Parent',gH);
    if mod(h,30)==0
        lab = sprintf('%d',h/10); if h==0, lab='N'; elseif h==90, lab='E'; elseif h==180, lab='S'; elseif h==270, lab='W'; end
        text(axH,0.72*cos(a),0.72*sin(a),lab,'Color','w','FontSize',11,'FontWeight','bold', ...
            'HorizontalAlignment','center','Rotation',-h,'Parent',gH);
    end
end
patch(axH,[0 -0.07 0.07],[1.0 1.12 1.12],[1 .6 0],'EdgeColor','none');
plot(axH,[0 0],[-0.35 0.35],'-','Color',[1 .6 0],'LineWidth',4);
plot(axH,[-0.3 0.3],[0.08 0.08],'-','Color',[1 .6 0],'LineWidth',4);
plot(axH,[-0.12 0.12],[-0.3 -0.3],'-','Color',[1 .6 0],'LineWidth',3);
tH = text(axH,0,-1.2,'','Color','w','FontSize',13,'FontWeight','bold','HorizontalAlignment','center');
text(axH,0,1.22,'HEADING (zeroed)','Color',[.8 .8 .8],'FontSize',10,'HorizontalAlignment','center');

axY = axes(fig,'Position',[0.6 0.56 0.37 0.36],'Color',[.08 .08 .09],'XColor','w','YColor','w'); hold(axY,'on'); grid(axY,'on');
ylabel(axY,'ROS yaw [deg]  (+ = left)'); hYaw = plot(axY,nan,nan,'c-','LineWidth',1.5);
tR = title(axY,'','Color','w');
axG = axes(fig,'Position',[0.6 0.12 0.37 0.34],'Color',[.08 .08 .09],'XColor','w','YColor','w'); hold(axG,'on'); grid(axG,'on');
ylabel(axG,'gyro z [deg/s]'); xlabel(axG,'time [s]'); hGz = plot(axG,nan,nan,'y-','LineWidth',1.2);

WIN = 15; N = 3000; buf = nan(N,3); nb = 0;
t0 = tic; tRate = tic; nMsg = 0; lastStamp = -1; rateHz = 0;
while ishandle(fig) && toc(t0) < durationS
    m = sub.LatestMessage;
    if ~isempty(m)
        st = double(m.header.stamp.sec) + 1e-9*double(m.header.stamp.nanosec);
        if st ~= lastStamp
            lastStamp = st; nMsg = nMsg + 1;
            q = double([m.orientation.w m.orientation.x m.orientation.y m.orientation.z]);
            if norm(q) > 0.5
                q = q/norm(q); R = quatToR(q);
                yaw = atan2(R(2,1),R(1,1)); pitch = asin(max(min(-R(3,1),1),-1)); roll = atan2(R(3,2),R(3,3));
                if getappdata(fig,'zeroReq'), setappdata(fig,'yaw0',yaw); setappdata(fig,'zeroReq',false); end
                yawZ = atan2(sin(yaw-getappdata(fig,'yaw0')), cos(yaw-getappdata(fig,'yaw0')));
                bankDeg = rad2deg(roll); noseUpDeg = -rad2deg(pitch); hdg = mod(-rad2deg(yawZ),360);
                set(gA,'Matrix',makehgtform('zrotate',deg2rad(bankDeg),'translate',[0 -noseUpDeg*K 0]));
                set(gH,'Matrix',makehgtform('zrotate',deg2rad(hdg)));
                set(gB,'Matrix',makehgtform('zrotate',deg2rad(bankDeg)));
                set(tA,'String',sprintf('bank %+5.1f%s   nose %+5.1f%s', bankDeg, char(176), noseUpDeg, char(176)));
                set(tH,'String',sprintf('%03.0f%s', hdg, char(176)));
                gz = rad2deg(double(m.angular_velocity.z));
                nb = nb + 1; if nb > N, buf = circshift(buf,-1,1); nb = N; end
                buf(nb,:) = [toc(t0) rad2deg(yawZ) gz];
            end
        end
    end
    if nb > 1
        k = buf(1:nb,1) >= buf(nb,1) - WIN; b = buf(k,:);
        set(hYaw,'XData',b(:,1),'YData',b(:,2)); set(hGz,'XData',b(:,1),'YData',b(:,3));
        xl = [max(0,b(end,1)-WIN) max(WIN,b(end,1))]; xlim(axY,xl); xlim(axG,xl);
    end
    if toc(tRate) >= 1
        rateHz = nMsg/toc(tRate); nMsg = 0; tRate = tic;
        set(tR,'String',sprintf('/bno055/imu  %.0f Hz', rateHz));
    end
    drawnow limitrate; pause(0.03);
end
clear sub node
end

function R = quatToR(q)
w=q(1); x=q(2); y=q(3); z=q(4);
R = [1-2*(y^2+z^2) 2*(x*y-w*z)   2*(x*z+w*y);
     2*(x*y+w*z)   1-2*(x^2+z^2) 2*(y*z-w*x);
     2*(x*z-w*y)   2*(y*z+w*x)   1-2*(x^2+y^2)];
end
