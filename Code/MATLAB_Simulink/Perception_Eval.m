function R = Perception_Eval(mode, durationS, tag, truthCm)
% Perception evaluation with switchable sensors (cam / cam_lidar / cam_lidar_imu) and timing logs; same pipeline as Perception_Worker, publishes nothing.
if nargin < 1 || strlength(string(mode)) == 0, mode = "cam_lidar_imu"; end
if nargin < 2 || isempty(durationS), durationS = 60; end
if nargin < 3 || strlength(string(tag)) == 0, tag = "run"; end
if nargin < 4, truthCm = []; end
mode = string(mode);  tag = string(tag);
useLidar = contains(mode, "lidar");  useImu = contains(mode, "imu");
warning('off','all');
cd('D:\Documents\Disertatie\Matlab');
vp = Vehicle_Params();

DETECT_THRESH = 0.40;  PUB_HZ = 10;  maxRange = 4.0;
OFFSET   = deg2rad(0);  FOV_HALF = deg2rad(vp.lidar_fov_deg/2);
LID_MAXR = 1.8; LID_GAP = 0.12; LID_MINPTS = 1; LID_MAXW = 0.03;
MATCH_R = 0.35; TIMEOUT = 0.8; ALPHA = 0.7;

S1 = load('coneDetector.mat', 'detector');   detector = S1.detector;
S2 = load('ground_homography.mat');          tform    = S2.tform;
stopDetector = yoloxObjectDetector("small-coco");
STOP_THRESH = 0.10;
FLIP_180 = true; if isfield(S2,'FLIP_180'), FLIP_180 = S2.FLIP_180; end
hasUndistort = false;
if isfile('camera_calib.mat')
    Sc = load('camera_calib.mat','intrinsics'); camIntrinsics = Sc.intrinsics; hasUndistort = true;
end
execEnv = 'cpu'; try, gpuDevice; execEnv = 'gpu'; catch, end

setenv('FASTDDS_BUILTIN_TRANSPORTS','UDPv4');
node = ros2node('/perception_eval', 0);
videoSub = ros2subscriber(node, '/image_raw/compressed', 'sensor_msgs/CompressedImage', ...
    'Reliability','besteffort','Durability','volatile','Depth',1);
lidarSub = ros2subscriber(node, '/scan', 'sensor_msgs/LaserScan', ...
    'Reliability','besteffort','Durability','volatile','Depth',1);
imuSub   = ros2subscriber(node, '/bno055/imu', 'sensor_msgs/Imu', ...
    'Reliability','besteffort','Durability','volatile','Depth',1);

% warm-up: first GPU inference is slow
fprintf('Warming up the detector...\n');
t0w = tic; while isempty(videoSub.LatestMessage) && toc(t0w) < 10, pause(0.1); end
if ~isempty(videoSub.LatestMessage)
    f0 = rosReadImage(videoSub.LatestMessage);
    detect(detector, f0, 'Threshold', DETECT_THRESH, 'ExecutionEnvironment', execEnv);
    detect(stopDetector, f0, 'Threshold', STOP_THRESH, 'ExecutionEnvironment', execEnv);
end

nMax = ceil(durationS * PUB_HZ * 1.5) + 50;
L.t = nan(nMax,1); L.cycleMs = nan(nMax,1); L.coneMs = nan(nMax,1); L.stopMs = nan(nMax,1);
L.prepMs = nan(nMax,1); L.imgAgeMs = nan(nMax,1); L.newFrame = false(nMax,1);
L.nCam = nan(nMax,1); L.nLid = nan(nMax,1); L.dYawDeg = nan(nMax,1);
L.cones = cell(nMax,1);

tr = struct('x',[],'y',[],'c',[],'camT',[],'lidT',[]);
prevYaw = NaN; lastStamp = -1;
rate = rateControl(PUB_HZ); reset(rate);
tGlobal = tic; k = 0;
fprintf('Logging mode "%s" for %d s...\n', mode, durationS);
while toc(tGlobal) < durationS && k < nMax
    k = k + 1;  tc = tic;  tNow = toc(tGlobal);  L.t(k) = tNow;

    camCones = zeros(0,3);
    msg = videoSub.LatestMessage;
    if ~isempty(msg)
        try
            st = double(msg.header.stamp.sec) + double(msg.header.stamp.nanosec)*1e-9;
            L.newFrame(k) = st ~= lastStamp;  lastStamp = st;
            tp = tic;
            frame = rosReadImage(msg);
            if FLIP_180, frame = frame(end:-1:1, end:-1:1, :); end
            if hasUndistort, frame = undistortFisheyeImage(frame, camIntrinsics); end
            L.prepMs(k) = toc(tp)*1000;
            ti = tic;
            [bb, ~, lb] = detect(detector, frame, 'Threshold', DETECT_THRESH, 'ExecutionEnvironment', execEnv);
            L.coneMs(k) = toc(ti)*1000;
            for i = 1:size(bb,1)
                cid = colourId(string(lb(i)));
                if cid == 0, continue; end
                u = bb(i,1)+bb(i,3)/2;  v = bb(i,2)+bb(i,4);
                g = transformPointsForward(tform, [u v]);
                if g(1) > 0 && g(1) < maxRange && abs(g(2)) < 3
                    camCones(end+1,:) = [g(1), g(2), cid];
                end
            end
            ti = tic;
            detect(stopDetector, frame, 'Threshold', STOP_THRESH, 'ExecutionEnvironment', execEnv);
            L.stopMs(k) = toc(ti)*1000;
            L.imgAgeMs(k) = (posixtime(datetime('now','TimeZone','UTC')) - st) * 1000;
        catch
        end
    end
    L.nCam(k) = size(camCones,1);

    lidCones = zeros(0,2);
    if useLidar
        smsg = lidarSub.LatestMessage;
        if ~isempty(smsg)
            try
                r = double(smsg.ranges);
                a = double(smsg.angle_min)+(0:numel(r)-1)'*double(smsg.angle_increment)+OFFSET;
                a = mod(a+pi,2*pi)-pi; keep = abs(a) <= FOV_HALF; r = r(keep); a = a(keep);
                [lx, ly] = detectConeClusters(r, a, vp.lidar_x_m, LID_MAXR, LID_GAP, LID_MINPTS, LID_MAXW);
                lidCones = [lx(:) ly(:)];
            catch
            end
        end
    end
    L.nLid(k) = size(lidCones,1);

    dYaw = 0;
    imsg = imuSub.LatestMessage;                 
    if ~isempty(imsg)
        try
            q = [imsg.orientation.w, imsg.orientation.x, imsg.orientation.y, imsg.orientation.z];
            if norm(q) > 0
                e = quat2eul(q); yaw = e(1);
                if ~isnan(prevYaw), dYaw = atan2(sin(yaw-prevYaw), cos(yaw-prevYaw)); end
                prevYaw = yaw;
            end
        catch
        end
    end
    L.dYawDeg(k) = rad2deg(dYaw);
    if ~useImu, dYaw = 0; end

    tr = updateConeTracks(tr, camCones, lidCones, dYaw, MATCH_R, TIMEOUT, ALPHA, maxRange, tNow);
    kc = tr.c >= 1 & tr.c <= 4;
    L.cones{k} = [tr.x(kc)', tr.y(kc)', tr.c(kc)'];
    L.cycleMs(k) = toc(tc)*1000;
    waitfor(rate);
end
clear videoSub lidarSub imuSub node
fn = fieldnames(L); for i = 1:numel(fn), L.(fn{i}) = L.(fn{i})(1:k); end

nf = L.newFrame;
S.mode = mode; S.tag = tag; S.cycles = k;
S.loopHz = (k-1) / (L.t(end) - L.t(1));
S.newFrameHz = sum(nf) / (L.t(end) - L.t(1));
S.coneInferMs_mean = mean(L.coneMs(nf),'omitnan');  S.coneInferMs_p95 = prctile(L.coneMs(nf),95);
S.stopInferMs_mean = mean(L.stopMs(nf),'omitnan');  S.stopInferMs_p95 = prctile(L.stopMs(nf),95);
S.prepMs_mean = mean(L.prepMs(nf),'omitnan');
S.cycleMs_mean = mean(L.cycleMs,'omitnan');  S.cycleMs_p95 = prctile(L.cycleMs,95);
S.imgToConesMs_median = median(L.imgAgeMs(nf),'omitnan');  S.imgToConesMs_p95 = prctile(L.imgAgeMs(nf),95);
nPub = cellfun(@(c) size(c,1), L.cones);
S.tracks_mean = mean(nPub);  S.tracks_sd = std(nPub);
S.yawRange_deg = sum(L.dYawDeg,'omitnan');

if ~isempty(truthCm)
    T = double(truthCm)/100;  nT = size(T,1);
    err = nan(k, nT);
    for c = 1:k
        C = L.cones{c};
        if isempty(C), continue; end
        for i = 1:nT
            d = hypot(C(:,1)-T(i,1), C(:,2)-T(i,2));
            [dm, ~] = min(d);
            if dm <= MATCH_R, err(c,i) = dm; end
        end
    end
    S.detectRate = mean(~isnan(err(:)));
    S.posRMSE_cm = sqrt(mean(err(~isnan(err)).^2))*100;
    S.posSD_cm   = mean(std(err,0,1,'omitnan'),'omitnan')*100;
    S.dropouts   = sum(sum(diff(isnan(err)) == 1));
end

disp(struct2table(S, 'AsArray', true));
outDir = fullfile('D:\Documents\Disertatie\bags', char(datetime('now','Format','yyyy-MM-dd')));
if ~isfolder(outDir), mkdir(outDir); end
base = fullfile(outDir, sprintf('perception_%s_%s_%s', tag, mode, char(datetime('now','Format','HHmmss'))));
R.summary = S; R.log = L; R.truthCm = truthCm;
save(base + ".mat", 'R');
f = fullfile(outDir, 'perception_eval_summary.csv');
Tn = struct2table(S, 'AsArray', true);
if isfile(f)
    try, Tn = [readtable(f,'TextType','string'); Tn]; catch, end
end
try, writetable(Tn, f); catch, writetable(struct2table(S,'AsArray',true), base + "_summary.csv"); end
fprintf('Saved: %s.mat  (+ %s)\n', base, f);
end

function [cxF, cyL] = detectConeClusters(r, a, lidarX, maxR, gap, minPts, maxW)
    cxF = []; cyL = [];
    v = isfinite(r) & r>0.15 & r<maxR; r = r(v); a = a(v);
    if numel(r) < minPts, return; end
    [a, o] = sort(a); r = r(o);
    xs = r.*cos(a); ys = r.*sin(a);
    seg = [0; cumsum(hypot(diff(xs), diff(ys)) > gap)];
    for sID = unique(seg)'
        idx = seg == sID;
        if nnz(idx) < minPts, continue; end
        sx = xs(idx); sy = ys(idx);
        if hypot(sx(end)-sx(1), sy(end)-sy(1)) <= maxW
            cxF(end+1) = mean(sx) + lidarX; 
            cyL(end+1) = mean(sy);        
        end
    end
end

function tr = updateConeTracks(tr, cam, lid, dYaw, matchR, timeout, alpha, maxR, tNow)
    if ~isempty(tr.x) && abs(dYaw) > 1e-4
        c = cos(-dYaw); s = sin(-dYaw);
        X = c*tr.x - s*tr.y;  Y = s*tr.x + c*tr.y;  tr.x = X; tr.y = Y;
    end
    for i = 1:size(cam,1)
        [d,j] = nn(tr.x,tr.y,cam(i,1),cam(i,2));
        if ~isempty(j) && d <= matchR
            tr.x(j)=(1-alpha)*tr.x(j)+alpha*cam(i,1);
            tr.y(j)=(1-alpha)*tr.y(j)+alpha*cam(i,2);
            tr.c(j)=cam(i,3); tr.camT(j)=tNow;
        else
            tr.x(end+1)=cam(i,1); tr.y(end+1)=cam(i,2); tr.c(end+1)=cam(i,3); tr.camT(end+1)=tNow; tr.lidT(end+1)=-inf; 
        end
    end
    for i = 1:size(lid,1)
        [d,j] = nn(tr.x,tr.y,lid(i,1),lid(i,2));
        if ~isempty(j) && d <= matchR
            tr.x(j)=(1-alpha)*tr.x(j)+alpha*lid(i,1);
            tr.y(j)=(1-alpha)*tr.y(j)+alpha*lid(i,2);
            tr.lidT(j)=tNow;
        else
            tr.x(end+1)=lid(i,1); tr.y(end+1)=lid(i,2); tr.c(end+1)=0; tr.camT(end+1)=-inf; tr.lidT(end+1)=tNow; 
        end
    end
    if ~isempty(tr.x)
        seen = max(tr.camT, tr.lidT);
        k = (tNow - seen) <= timeout & tr.x > 0 & tr.x < maxR & abs(tr.y) < 3;
        tr.x=tr.x(k); tr.y=tr.y(k); tr.c=tr.c(k); tr.camT=tr.camT(k); tr.lidT=tr.lidT(k);
    end
end

function [d,j] = nn(tx,ty,x,y)
    if isempty(tx), d=inf; j=[]; return; end
    [d,j] = min(hypot(tx-x, ty-y));
end

function id = colourId(name)
    switch name
        case "Blue_Cone",         id = 1;
        case "Yellow_Cone",       id = 2;
        case "Orange_Cone",       id = 3;
        case "Large_Orange_Cone", id = 4;
        otherwise,                id = 0;
    end
end
