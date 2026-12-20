function Perception_Worker(folder)
% Camera-LiDAR-IMU cone perception on a parallel worker; publishes coloured tracks on /cones and /stop_sign.
warning('off','all');
if nargin >= 1 && ~isempty(folder) && isfolder(folder), cd(folder); end
vp = Vehicle_Params();

DETECT_THRESH = 0.40;  PUB_HZ = 10;  maxRange = 4.0;
OFFSET   = deg2rad(0);     % LiDAR yaw offset, same as Controller
FOV_HALF = deg2rad(vp.lidar_fov_deg/2);
LID_MAXR = 1.8; LID_GAP = 0.12; LID_MINPTS = 1; LID_MAXW = 0.03;  
MATCH_R = 0.35; TIMEOUT = 0.8; ALPHA = 0.7; 

S1 = load('coneDetector.mat', 'detector');   detector = S1.detector;
S2 = load('ground_homography.mat');          tform    = S2.tform;
stopDetector = yoloxObjectDetector("small-coco");
STOP_THRESH  = 0.10;  STOP_AREA_FRAC = 0.006;  STOP_HITS = 1;
stopHits = 0;
FLIP_180 = true; if isfield(S2,'FLIP_180'), FLIP_180 = S2.FLIP_180; end
hasUndistort = false;
if isfile('camera_calib.mat')
    Sc = load('camera_calib.mat','intrinsics'); camIntrinsics = Sc.intrinsics; hasUndistort = true;
end
execEnv = 'cpu'; try, gpuDevice; execEnv = 'gpu'; catch, end

setenv('FASTDDS_BUILTIN_TRANSPORTS','UDPv4');   % avoids Fast DDS shared-memory lock hangs between processes
node = ros2node('/perception_node', 0);
videoSub = ros2subscriber(node, '/image_raw/compressed', 'sensor_msgs/CompressedImage', ...
    'Reliability','besteffort','Durability','volatile','Depth',1);
lidarSub = ros2subscriber(node, '/scan', 'sensor_msgs/LaserScan', ...
    'Reliability','besteffort','Durability','volatile','Depth',1);
imuSub   = ros2subscriber(node, '/bno055/imu', 'sensor_msgs/Imu', ...
    'Reliability','besteffort','Durability','volatile','Depth',1);
conePub = ros2publisher(node, '/cones', 'std_msgs/Float32MultiArray');
stopPub = ros2publisher(node, '/stop_sign', 'std_msgs/Bool');

tr = struct('x',[],'y',[],'c',[],'camT',[],'lidT',[]);
prevYaw = NaN; tGlobal = tic;
rate = rateControl(PUB_HZ); reset(rate);

while true                                    
    tNow = toc(tGlobal);  stopFlag = false;

    camCones = zeros(0,3);
    msg = videoSub.LatestMessage;
    if ~isempty(msg)
        try
            frame = rosReadImage(msg);
            if FLIP_180, frame = frame(end:-1:1, end:-1:1, :); end
            if hasUndistort, frame = undistortFisheyeImage(frame, camIntrinsics); end
            [bb, ~, lb] = detect(detector, frame, 'Threshold', DETECT_THRESH, 'ExecutionEnvironment', execEnv);
            for i = 1:size(bb,1)
                cid = colourId(string(lb(i)));
                if cid == 0, continue; end
                u = bb(i,1)+bb(i,3)/2;  v = bb(i,2)+bb(i,4);
                g = transformPointsForward(tform, [u v]);
                if g(1) > 0 && g(1) < maxRange && abs(g(2)) < 3
                    camCones(end+1,:) = [g(1), g(2), cid]; 
                end
            end
            [sbb, ~, slb] = detect(stopDetector, frame, 'Threshold', STOP_THRESH, 'ExecutionEnvironment', execEnv);
            fa = size(frame,1)*size(frame,2);
            seen = false;
            for i = 1:size(sbb,1)
                if slb(i) == "stop sign" && (sbb(i,3)*sbb(i,4)) >= STOP_AREA_FRAC*fa, seen = true; end
            end
            if seen, stopHits = stopHits + 1; else, stopHits = 0; end
            stopFlag = stopHits >= STOP_HITS;
        catch
        end
    end

    lidCones = zeros(0,2);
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

    tr = updateConeTracks(tr, camCones, lidCones, dYaw, MATCH_R, TIMEOUT, ALPHA, maxRange, tNow);

    % only coloured tracks are published
    kc = tr.c >= 1 & tr.c <= 4;
    coneList = [tr.x(kc)', tr.y(kc)', tr.c(kc)'];
    cMsg = ros2message('std_msgs/Float32MultiArray');
    cMsg.data = single(reshape(coneList', [], 1));
    send(conePub, cMsg);
    sMsg = ros2message('std_msgs/Bool'); sMsg.data = stopFlag; send(stopPub, sMsg);
    waitfor(rate);
end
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
    % vehicle turned by +dYaw -> tracks rotate by -dYaw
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
