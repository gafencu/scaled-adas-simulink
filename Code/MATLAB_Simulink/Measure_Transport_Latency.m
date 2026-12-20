function R = Measure_Transport_Latency(durationS, tag, warmupS)
% Per-topic receive rate, jitter and transport latency (receive time - header stamp; Pi clock synced by chrony).
if nargin < 1 || isempty(durationS), durationS = 60; end
if nargin < 2 || strlength(string(tag)) == 0, tag = "run"; end
if nargin < 3 || isempty(warmupS), warmupS = 20; end   % discarded start-up transient
tag = string(tag);

topics = { "/scan",                 "sensor_msgs/LaserScan";
           "/bno055/imu",           "sensor_msgs/Imu";
           "/bno055/imu_raw",       "sensor_msgs/Imu";
           "/image_raw/compressed", "sensor_msgs/CompressedImage" };
nT   = size(topics,1);
maxN = 200 * durationS + 1000;

tRecv  = nan(maxN, nT);
tStamp = nan(maxN, nT);
nMsg   = zeros(1, nT);

node = ros2node("/latency_logger", 0);
subs = cell(1, nT);
for k = 1:nT
    subs{k} = ros2subscriber(node, topics{k,1}, topics{k,2}, @(m) onMsg(m, k), ...
        "Reliability","besteffort","Durability","volatile", ...
        "History","keeplast","Depth",1);
end

fprintf('Logging %s for %d s + %d s warm-up (tag "%s")...\n', strjoin(string(topics(:,1)'), ', '), durationS, warmupS, tag);
tWarmEnd = posixtime(datetime('now','TimeZone','UTC')) + warmupS;
t0 = tic;
while toc(t0) < durationS + warmupS
    pause(0.05);
end
clear subs node

R = struct('tag', tag, 'when', datetime('now'), 'durationS', durationS, 'warmupS', warmupS, 'topics', {topics(:,1)});
rows = {};
fprintf('\n(duplicates removed; LiDAR stamp = start of the rotation, so ~1 scan period is included)\n%-24s %6s %8s %8s %9s %9s %9s %9s %9s\n', 'Topic', 'N', 'Rate Hz', 'Jit ms', ...
        'Lat mean', 'Lat med', 'Lat p95', 'Lat max', 'Lat SD');
for k = 1:nT
    n  = nMsg(k);
    if n < 2
        fprintf('%-24s %6d   (no or too few messages)\n', topics{k,1}, n);
        continue
    end
    tr = tRecv(1:n, k);  ts = tStamp(1:n, k);
    keep = tr >= tWarmEnd;  tr = tr(keep);  ts = ts(keep);  n = numel(tr);
    if n < 2
        fprintf('%-24s %6d   (no messages after warm-up)\n', topics{k,1}, n);
        continue
    end
    % bridge can deliver duplicate frames: keep first arrival
    [~, ia] = unique(round(ts*1e6), 'stable');
    nDup = n - numel(ia);
    tr = tr(ia);  ts = ts(ia);  n = numel(ia);
    lat = (tr - ts) * 1000;
    dt  = diff(tr) * 1000;
    S.topic = topics{k,1};  S.n = n;  S.nDuplicates = nDup;
    S.rateHz   = (n-1) / max(tr(end) - tr(1), eps);
    S.jitterMs = std(dt);
    S.latMeanMs = mean(lat);  S.latMedMs = median(lat);
    S.latP95Ms  = prctile(lat, 95);  S.latMaxMs = max(lat);  S.latSdMs = std(lat);
    S.tRecv = tr;  S.tStamp = ts;  S.latMs = lat;
    R.(matlab.lang.makeValidName(topics{k,1})) = S;
    fprintf('%-24s %6d %8.2f %8.1f %9.1f %9.1f %9.1f %9.1f %9.1f\n', topics{k,1}, n, ...
        S.rateHz, S.jitterMs, S.latMeanMs, S.latMedMs, S.latP95Ms, S.latMaxMs, S.latSdMs);
    rows(end+1,:) = {topics{k,1}, n, S.rateHz, S.jitterMs, S.latMeanMs, S.latMedMs, ...
                     S.latP95Ms, S.latMaxMs, S.latSdMs};
end

outDir = fullfile('D:\Documents\Disertatie\bags', char(datetime('now','Format','yyyy-MM-dd')));
if ~isfolder(outDir), mkdir(outDir); end
base = fullfile(outDir, sprintf('latency_%s_%s', tag, char(datetime('now','Format','HHmmss'))));
save(base + ".mat", 'R');
if ~isempty(rows)
    T = cell2table(rows, 'VariableNames', {'topic','n','rate_hz','jitter_ms', ...
        'lat_mean_ms','lat_median_ms','lat_p95_ms','lat_max_ms','lat_sd_ms'});
    writetable(T, base + ".csv");
end
fprintf('\nSaved: %s.mat / .csv\n', base);

    function onMsg(msg, k)
        now_s = posixtime(datetime('now', 'TimeZone', 'UTC'));
        i = nMsg(k) + 1;
        if i > maxN, return; end
        nMsg(k) = i;
        tRecv(i, k)  = now_s;
        tStamp(i, k) = double(msg.header.stamp.sec) + double(msg.header.stamp.nanosec) * 1e-9;
    end
end
