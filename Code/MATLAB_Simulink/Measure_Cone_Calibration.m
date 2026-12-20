function T = Measure_Cone_Calibration(truthCm, tag, collectS)
% Calibration accuracy: averages /cones over collectS s and compares with tape-measured positions truthCm [x y] in cm (front-axle frame, y left).
if nargin < 2 || strlength(string(tag)) == 0, tag = "batch"; end
if nargin < 3 || isempty(collectS), collectS = 5; end
MATCH_R = 0.30;                                   

truth = double(truthCm) / 100;
nT = size(truth, 1);

node = ros2node("/calib_logger", 0);
sub  = ros2subscriber(node, "/cones", "std_msgs/Float32MultiArray", ...
    "Reliability","besteffort","Durability","volatile","History","keeplast","Depth",1);

est  = cell(nT, 1);
nMsg = 0;
t0 = tic;
fprintf('Collecting /cones for %d s ...\n', collectS);
while toc(t0) < collectS
    try
        m = receive(sub, 1);
    catch
        continue
    end
    nMsg = nMsg + 1;
    d = double(m.data(:));
    if numel(d) < 3, continue; end
    C = reshape(d, 3, []).';                      
    for i = 1:nT
        dist = hypot(C(:,1) - truth(i,1), C(:,2) - truth(i,2));
        [dm, j] = min(dist);
        if dm <= MATCH_R
            est{i}(end+1, :) = C(j, 1:2);
        end
    end
end
clear sub node
if nMsg == 0
    error('No /cones messages received. Is Publish_Cones running in the other MATLAB?');
end

rows = [];
fprintf('\n%5s %8s %8s %8s %8s %7s %7s %7s %5s\n', 'Pt', 'x_true', 'y_true', 'x_est', 'y_est', 'ex cm', 'ey cm', 'e cm', 'n');
for i = 1:nT
    if isempty(est{i})
        fprintf('%5d %8.2f %8.2f   (not detected)\n', i, truth(i,1), truth(i,2));
        continue
    end
    e  = median(est{i}, 1);
    ex = e(1) - truth(i,1);  ey = e(2) - truth(i,2);  er = hypot(ex, ey);
    fprintf('%5d %8.2f %8.2f %8.3f %8.3f %7.1f %7.1f %7.1f %5d\n', i, truth(i,1), truth(i,2), ...
        e(1), e(2), ex*100, ey*100, er*100, size(est{i},1));
    rows(end+1, :) = [truth(i,:), e, ex, ey, er, size(est{i},1)]; 
end

outDir = fullfile('D:\Documents\Disertatie\bags', char(datetime('now','Format','yyyy-MM-dd')));
if ~isfolder(outDir), mkdir(outDir); end
f = fullfile(outDir, 'cone_calibration.csv');
if ~isempty(rows)
    Tnew = array2table(rows, 'VariableNames', {'x_true_m','y_true_m','x_est_m','y_est_m', ...
        'ex_m','ey_m','err_m','n_samples'});
    Tnew.batch = repmat(string(tag), height(Tnew), 1);
    if isfile(f)
        T = [readtable(f, 'TextType','string'); Tnew];
    else
        T = Tnew;
    end
    writetable(T, f);
else
    T = table();
    if isfile(f), T = readtable(f, 'TextType','string'); end
end

if ~isempty(T)
    err = T.err_m * 100;
    fprintf(['\nALL POINTS so far: N = %d | RMSE = %.1f cm | mean = %.1f cm | max = %.1f cm\n' ...
             '                   RMSE x = %.1f cm | RMSE y = %.1f cm | %d not detected in this batch\n'], ...
        numel(err), sqrt(mean(err.^2)), mean(err), max(err), ...
        sqrt(mean((T.ex_m*100).^2)), sqrt(mean((T.ey_m*100).^2)), nT - size(rows,1));
    fprintf('Saved: %s\n', f);
end
end
