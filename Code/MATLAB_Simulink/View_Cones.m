function View_Cones(durationS)
% Listen-only view of camera, /cmd_drive, LiDAR and /cones (publishes nothing).
if nargin < 1 || isempty(durationS), durationS = inf; end
cd('D:\Documents\Disertatie\Matlab');
vp = Vehicle_Params();
FLIP_180 = true;
S2 = load('ground_homography.mat'); if isfield(S2,'FLIP_180'), FLIP_180 = S2.FLIP_180; end

LIDAR_OFFSET_DEG = vp.lidar_yaw_offset_deg;
OFFSET   = deg2rad(LIDAR_OFFSET_DEG);
maxRange = 2.5;  PRED_LEN = 1.0;
SCENTER = 1500; SMAX = 1900; SSIGN = -1; MAXDEG = 28.8; SGAIN = (SMAX-SCENTER)/MAXDEG;  % as Controller
STOPD = 0.25; SAFED = 0.60;
KP = 0.7; FRONTFOV = 160; MAXR = 3.0; LD = 0.50;
LID_MAXR = 1.8; LID_GAP = 0.12; LID_MAXW = 0.03;  % as Perception_Worker

setenv('FASTDDS_BUILTIN_TRANSPORTS','UDPv4');   % avoids Fast DDS shared-memory lock hangs between processes
node = ros2node('/view_cones', 0);
qos = {'Reliability','besteffort','Durability','volatile','Depth',1};
camSub  = ros2subscriber(node, '/image_raw/compressed', 'sensor_msgs/CompressedImage', qos{:});
coneSub = ros2subscriber(node, '/cones', 'std_msgs/Float32MultiArray', qos{:});
scanSub = ros2subscriber(node, '/scan', 'sensor_msgs/LaserScan', qos{:});
cmdSub  = ros2subscriber(node, '/cmd_drive', 'std_msgs/Int32MultiArray', qos{:});
stopSub = ros2subscriber(node, '/stop_sign', 'std_msgs/Bool', qos{:});

fig = figure('Name','ADAS view - what ADAS_Model sees and commands','NumberTitle','off','Position',[40 40 1340 800]);

axCam = axes('Position',[0.04 0.56 0.42 0.40]);
hImg  = imshow(zeros(480,640,3,'uint8'),'Parent',axCam); title(axCam,'Camera');

axTop = axes('Position',[0.52 0.08 0.45 0.84]); hold(axTop,'on'); grid(axTop,'on'); axis(axTop,'equal');
xlim(axTop,[-1.5 1.5]); ylim(axTop,[-0.2 maxRange]); set(axTop,'XDir','reverse');
xlabel(axTop,'y left [m]'); ylabel(axTop,'x forward [m]');
title(axTop,'Top-down: LiDAR + /cones + track');
plot(axTop,[-1.5 1.5],[1 1]*(vp.lidar_x_m+STOPD),'r:','LineWidth',1.5);
plot(axTop,[-1.5 1.5],[1 1]*(vp.lidar_x_m+SAFED),':','Color',[1 .6 0],'LineWidth',1.5);
plot(axTop, 0, 0, 'k^','MarkerFaceColor','k','MarkerSize',10);
hScan = plot(axTop, nan, nan, '.', 'Color',[0.55 0.55 0.55], 'MarkerSize',4);
hMid  = plot(axTop, nan, nan, '-',  'Color',[0 0.7 0], 'LineWidth',2);
hPred = plot(axTop, nan, nan, '--', 'Color',[1 0 1],   'LineWidth',2);
hGapRay  = plot(axTop, nan, nan, '-',  'Color',[.6 .6 .6], 'LineWidth',1);
hGapPath = plot(axTop, nan, nan, ':',  'Color',[.6 .6 .6],'LineWidth',1);
hLidC = plot(axTop, nan, nan, 'o', 'Color',[.2 .2 .2], 'MarkerSize',9, 'LineWidth',1.2);
hLB = plot(axTop, nan, nan, '-', 'Color',[.15 .3 .8], 'LineWidth',1.5);
hRB = plot(axTop, nan, nan, '-', 'Color',[.85 .65 0], 'LineWidth',1.5);
hLC = plot(axTop, nan, nan, '-', 'Color',[0 .8 .8], 'LineWidth',3);
hLP = plot(axTop, nan, nan, ':', 'Color',[0 .4 .7], 'LineWidth',3);
hB = plot(axTop,nan,nan,'s','MarkerFaceColor',[.12 .37 .75],'MarkerEdgeColor','k','MarkerSize',10);
hY = plot(axTop,nan,nan,'s','MarkerFaceColor',[.95 .78 0],'MarkerEdgeColor','k','MarkerSize',10);
hO = plot(axTop,nan,nan,'s','MarkerFaceColor',[1 .45 0],'MarkerEdgeColor','k','MarkerSize',10);
legend(axTop,[hLidC hLB hRB hLC hLP hMid hPred hGapRay],{'LiDAR cone clusters','LiDAR left boundary','LiDAR right boundary','LiDAR lane centre','LiDAR pure-pursuit path','Ideal track (camera cones)','Predicted path (cmd)','Widest gap (current fallback)'}, ...
    'AutoUpdate','off','Location','northoutside','Orientation','horizontal','NumColumns',3);
hMode = text(axTop, 1.45, -0.12, '', 'FontSize',11,'FontWeight','bold','Color',[0 .3 .6]);

axTel = axes('Position',[0.04 0.07 0.42 0.40]); hold(axTel,'on'); axis(axTel,'equal');
axis(axTel,[-1.15 1.5 -1.25 1.35]); axis(axTel,'off'); title(axTel,'Drive command (/cmd_drive)');
th = linspace(pi/2-deg2rad(MAXDEG), pi/2+deg2rad(MAXDEG), 30);
plot(axTel, cos(th), sin(th), 'Color',[0.8 0.8 0.8]);
plot(axTel, [0 0], [0 1], 'Color',[0.85 0.85 0.85]);
hNeedle = plot(axTel, [0 0], [0 0.95], 'r-', 'LineWidth', 4);
plot(axTel, [1.05 1.35], [0 0], 'Color',[0.7 0.7 0.7]);
hThr = patch(axTel, [1.08 1.08 1.32 1.32], [0 0 0 0], [0 0.7 0], 'EdgeColor','none');
text(axTel, 1.2, 1.15, 'THR', 'HorizontalAlignment','center','FontSize',9);
hTel  = text(axTel, 0, -1.0,  'waiting for /cmd_drive...', 'HorizontalAlignment','center','FontSize',11,'FontWeight','bold');
hRate = text(axTel, 0, -1.22, '', 'HorizontalAlignment','center','FontSize',9,'Color',[.3 .3 .3]);
hStop = text(axTel, -1.1, 1.3, '', 'FontSize',12,'FontWeight','bold','Color',[.85 0 0]);

t0 = tic; tLast = tic; nCones = 0; nCmd = 0; lastCmd = [];
while ishandle(fig) && toc(t0) < durationS
    m = camSub.LatestMessage;
    if ~isempty(m)
        try
            I = rosReadImage(m);
            if FLIP_180, I = I(end:-1:1, end:-1:1, :); end
            set(hImg,'CData',I);
        catch
        end
    end
    s = scanSub.LatestMessage;
    if ~isempty(s)
        r = double(s.ranges(:)); a = double(s.angle_min)+(0:numel(r)-1)'*double(s.angle_increment)+OFFSET;
        v = isfinite(r) & r > 0.15 & r < maxRange;
        set(hScan,'XData',r(v).*sin(a(v)),'YData',r(v).*cos(a(v))+vp.lidar_x_m);   % plot X = y (left), Y = x (forward)
        [cxF, cyL] = lidarClusters(r, a, vp.lidar_x_m, LID_MAXR, LID_GAP, LID_MAXW);
        set(hLidC,'XData',cyL,'YData',cxF);
        [Lb, Rb, Ce] = lidarLane([cxF(:) cyL(:)]);
        setXY(hLB, Lb); setXY(hRB, Rb);
        if size(Ce,1) >= 1
            setXY(hLC, [0 0; Ce]);
            lpSteer = KP*pursuit(Ce, LD, vp.wheelbase_m, MAXDEG);
            [qx, qy] = arcPath(lpSteer, vp.wheelbase_m, PRED_LEN); set(hLP,'XData',qy,'YData',qx);
        else
            setXY(hLC, zeros(0,2)); set(hLP,'XData',nan,'YData',nan);
        end
        [tgt, ok] = widestGap(r, a, FRONTFOV, MAXR);
        if ok
            L = 1.2; set(hGapRay,'XData',[0 L*sin(tgt)],'YData',vp.lidar_x_m+[0 L*cos(tgt)]);
            gSteer = max(min(KP*rad2deg(tgt), MAXDEG), -MAXDEG);
            [gx, gy] = arcPath(gSteer, vp.wheelbase_m, PRED_LEN); set(hGapPath,'XData',gy,'YData',gx);
        end
    end
    c = coneSub.LatestMessage;
    if ~isempty(c)
        d = double(c.data(:)); L = numel(d) - mod(numel(d),3);
        C = reshape(d(1:L),3,[]).'; if isempty(C), C = zeros(0,3); end
        set(hB,'XData',C(C(:,3)==1,2),'YData',C(C(:,3)==1,1));
        set(hY,'XData',C(C(:,3)==2,2),'YData',C(C(:,3)==2,1));
        set(hO,'XData',C(C(:,3)>=3,2),'YData',C(C(:,3)>=3,1));
        nB = nnz(C(:,3)==1); nY = nnz(C(:,3)==2);
        if nB>=1 && nY>=1, md = 'mode: PURE PURSUIT (cones)';
        elseif nY>=1,      md = 'mode: only yellow -> FULL LEFT';
        elseif nB>=1,      md = 'mode: only blue -> FULL RIGHT';
        else,              md = 'mode: NO CONES -> LiDAR GAP steering'; end
        set(hMode,'String',md);
        mid = gateMidpoints(C);
        if isempty(mid), set(hMid,'XData',nan,'YData',nan);
        else, set(hMid,'XData',[0; mid(:,2)],'YData',[0; mid(:,1)]); end
        nCones = nCones + 1;
    end
    cm = cmdSub.LatestMessage;
    if ~isempty(cm) && numel(cm.data) >= 2
        thrUs = double(cm.data(1)); stUs = double(cm.data(2));
        if ~isequal(lastCmd,[thrUs stUs]), nCmd = nCmd + 1; end   % identical repeats not counted
        lastCmd = [thrUs stUs];
        steerDeg = (stUs - SCENTER) / (SSIGN*SGAIN);              % + = left
        [pxF, pyL] = arcPath(steerDeg, vp.wheelbase_m, PRED_LEN);
        set(hPred,'XData',pyL,'YData',pxF);
        drad = deg2rad(steerDeg);
        set(hNeedle,'XData',[0 -sin(drad)*0.95],'YData',[0 cos(drad)*0.95]);
        h = max(min((thrUs-1500)/500,1),-1); set(hThr,'YData',[0 h h 0]);
        if h >= 0, set(hThr,'FaceColor',[0 0.7 0]); else, set(hThr,'FaceColor',[0.85 0 0]); end
        set(hTel,'String',sprintf('thr %d us   steer %d us  (%+.1f deg)', thrUs, stUs, steerDeg));
    end
    st = stopSub.LatestMessage;
    if ~isempty(st) && st.data, set(hStop,'String','STOP SIGN'); else, set(hStop,'String',''); end
    if toc(tLast) > 1
        dt = toc(tLast);
        set(hRate,'String',sprintf('/cones %.1f msg/s   |   /cmd_drive changes %.1f /s', nCones/dt, nCmd/dt));
        nCones = 0; nCmd = 0; tLast = tic;
    end
    drawnow limitrate;
    pause(0.05);
end
clear camSub coneSub scanSub cmdSub stopSub node
end

function mid = gateMidpoints(C)
b = C(C(:,3)==1,1:2); y = C(C(:,3)==2,1:2); mid = zeros(0,2);
for i = 1:size(b,1)
    if isempty(y), break; end
    [~,j] = min(hypot(y(:,1)-b(i,1), y(:,2)-b(i,2)));
    mid(end+1,:) = (b(i,:)+y(j,:))/2; 
end
if ~isempty(mid), [~,o] = sort(mid(:,1)); mid = mid(o,:); end
end

function [pxF, pyL] = arcPath(steerDeg, Lwb, len)
kappa = tan(deg2rad(steerDeg)) / Lwb; sv = linspace(0, len, 25);
if abs(kappa) < 1e-3, pxF = sv; pyL = zeros(size(sv));
else, R = 1/kappa; phi = sv/R; pxF = R*sin(phi); pyL = R*(1-cos(phi)); end
end

function [tgt, ok] = widestGap(r, a, frontFovDeg, maxR)
% as the Controller block
a = mod(a+pi,2*pi)-pi; r(~isfinite(r)|r<=0) = maxR; r = min(r, maxR);
sel = abs(a) <= deg2rad(frontFovDeg/2); fR = r(sel); fA = a(sel); tgt = 0; ok = false;
if isempty(fR), return; end
w = max(1,round(numel(fR)/40)); sR = movmean(fR,w); free = sR >= 0.7*max(sR);
bStart = 0; bLen = 0; cs = 0; cl = 0;
for i = 1:numel(free)
    if free(i), if cl==0, cs=i; end; cl=cl+1; if cl>bLen, bLen=cl; bStart=cs; end
    else, cl = 0; end
end
if bLen > 0, tgt = mean(fA(bStart:bStart+bLen-1)); else, [~,ix] = max(sR); tgt = fA(ix); end
ok = true;
end

function [cxF, cyL] = lidarClusters(r, a, lidarX, maxR, gap, maxW)
% as Perception_Worker detectConeClusters
cxF = []; cyL = [];
a = mod(a+pi,2*pi)-pi; v = isfinite(r) & r>0.15 & r<maxR & abs(a)<=pi/2; r = r(v); a = a(v);
if isempty(r), return; end
[a,o] = sort(a); r = r(o); xs = r.*cos(a); ys = r.*sin(a);
seg = [0; cumsum(hypot(diff(xs),diff(ys)) > gap)];
for sID = unique(seg)'
    idx = seg == sID; sx = xs(idx); sy = ys(idx);
    if hypot(sx(end)-sx(1), sy(end)-sy(1)) <= maxW
        cxF(end+1) = mean(sx) + lidarX; cyL(end+1) = mean(sy); 
    end
end
end

function setXY(h, P)
if isempty(P), set(h,'XData',nan,'YData',nan); else, set(h,'XData',P(:,2),'YData',P(:,1)); end
end

function [Lb, Rb, Ce] = lidarLane(P)
% chains clusters into left (y>0) and right (y<0) boundaries; centre = midpoints
STEP_MAX = 0.60;  Lb = zeros(0,2); Rb = zeros(0,2); Ce = zeros(0,2);
P = P(P(:,1) > 0 & P(:,1) < 2.2, :); if size(P,1) < 2, return; end
used = false(size(P,1),1);
[Lb, used] = chain(P, used, P(:,2) > 0, STEP_MAX);
[Rb, ~]    = chain(P, used, P(:,2) < 0, STEP_MAX);
if isempty(Lb) || isempty(Rb), return; end
for i = 1:size(Lb,1)
    [~, j] = min(hypot(Rb(:,1)-Lb(i,1), Rb(:,2)-Lb(i,2)));
    Ce(end+1,:) = (Lb(i,:) + Rb(j,:))/2; 
end
[~, o] = sort(Ce(:,1)); Ce = Ce(o,:);
end

function [C, used] = chain(P, used, seedMask, stepMax)
C = zeros(0,2); cand = find(seedMask & ~used); if isempty(cand), return; end
[~, k] = min(hypot(P(cand,1), P(cand,2))); cur = cand(k);
while true
    C(end+1,:) = P(cur,:); used(cur) = true; 
    d = hypot(P(:,1)-P(cur,1), P(:,2)-P(cur,2));
    ok = ~used & d < stepMax & P(:,1) > P(cur,1) - 0.05;
    if ~any(ok), break; end
    d(~ok) = inf; [~, cur] = min(d);
end
end

function steerDeg = pursuit(Ce, Ld, Lwb, maxDeg)
% as the Planning block (points shifted to the rear axle)
pts = [0 0; Ce(:,1)+Lwb Ce(:,2)]; la = pts(end,:);
for k = 1:size(pts,1), if hypot(pts(k,1),pts(k,2)) >= Ld, la = pts(k,:); break; end, end
alpha = atan2(la(2), la(1));
steerDeg = max(min(rad2deg(atan2(2*Lwb*sin(alpha), Ld)), maxDeg), -maxDeg);
end
