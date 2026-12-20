function Calibrate_Ground_Homography()
% Ground-plane homography from clicked floor markers (vehicle frame: front-axle centre, x forward, y left).
FLIP_180 = true;          % camera mounted upside down; read back by the perception code

node = ros2node('/calib_node', 0);
videoSub = ros2subscriber(node, '/image_raw/compressed', 'sensor_msgs/CompressedImage', ...
    'Reliability','besteffort','Durability','volatile','Depth',1);
disp('Waiting for a camera frame...');
frame = [];
for k = 1:20
    try, msg = receive(videoSub, 5); frame = rosReadImage(msg); catch, frame = []; end
    if ~isempty(frame), break; end
    pause(0.2);
end
clear node;
if isempty(frame)
    error('No camera image. Check on the Pi:  ros2 topic hz /image_raw/compressed');
end
if FLIP_180, frame = frame(end:-1:1, end:-1:1, :); end
if isfile('camera_calib.mat')
    Sc = load('camera_calib.mat', 'intrinsics');
    frame = undistortFisheyeImage(frame, Sc.intrinsics);
    disp('Applied fisheye undistortion (camera_calib.mat).');
else
    warning('No camera_calib.mat - run Camera_Calibration first for an accurate fit on the 160-deg lens.');
end
imwrite(frame, 'calib_frame.png');
fprintf('Got a %dx%d frame (saved calib_frame.png).\n', size(frame,2), size(frame,1));

clicks = zeros(0,2);
hFig = figure('Name', 'Calibration - click marker bases, then press ENTER');
hIm  = imshow(frame);
hAx  = ancestor(hIm, 'axes');
hold(hAx, 'on');
title(hAx, 'Click each marker base, then press ENTER.   (clicked: 0)');
set(hFig, 'WindowButtonDownFcn', @onClick);
set(hFig, 'KeyPressFcn', @onKey);
drawnow; pause(0.3); drawnow;
disp('Image window: click each marker base, then press ENTER (with the window focused).');
uiwait(hFig);

n = size(clicks, 1);
if n < 4
    error('Got %d points; need at least 4. Re-run, or use Fit_Homography_Manual.', n);
end
u = clicks(:,1);  v = clicks(:,2);

groundXY = zeros(n, 2);
for i = 1:n
    fprintf('Marker %d  (pixel %.0f, %.0f):\n', i, u(i), v(i));
    groundXY(i,1) = input('   measured x forward [m] = ');
    groundXY(i,2) = input('   measured y left    [m] = ');
end

tform = fitgeotrans([u, v], groundXY, 'projective');
save('ground_homography.mat', 'tform', 'FLIP_180');
proj = transformPointsForward(tform, [u v]);
err  = hypot(proj(:,1)-groundXY(:,1), proj(:,2)-groundXY(:,2));
fprintf('\nSaved ground_homography.mat (FLIP_180 = %d).\n', FLIP_180);
fprintf('Mean reprojection error: %.3f m   (max %.3f m)\n', mean(err), max(err));
if max(err) > 0.10
    warning('Error above 0.10 m - re-measure/re-click or add more spread-out points.');
end

hFig2 = figure('Name', 'Calibration check (top view)');
hAx2  = axes('Parent', hFig2); hold(hAx2, 'on'); axis(hAx2, 'equal'); grid(hAx2, 'on');
plot(hAx2, groundXY(:,2), groundXY(:,1), 'ko', 'MarkerFaceColor', 'g', 'DisplayName', 'measured');
plot(hAx2, proj(:,2),     proj(:,1),     'rx', 'MarkerSize', 10, 'DisplayName', 'projected');
plot(hAx2, 0, 0, 'b^', 'MarkerFaceColor', 'b', 'DisplayName', 'front axle');
legend(hAx2, 'Location', 'best'); xlabel(hAx2, 'y left [m]'); ylabel(hAx2, 'x forward [m]');
title(hAx2, 'Measured vs projected (should overlap)'); set(hAx2, 'XDir', 'reverse');

    function onClick(~, ~)
        cp = get(hAx, 'CurrentPoint');
        x = cp(1,1); y = cp(1,2);
        xl = get(hAx, 'XLim'); yl = get(hAx, 'YLim');
        if x < xl(1) || x > xl(2) || y < yl(1) || y > yl(2), return; end
        clicks(end+1, :) = [x, y];
        plot(hAx, x, y, 'r+', 'MarkerSize', 14, 'LineWidth', 2);
        text(x+6, y, sprintf('%d', size(clicks,1)), 'Parent', hAx, ...
            'Color', 'y', 'FontWeight', 'bold');
        title(hAx, sprintf('Click each marker base, then press ENTER.   (clicked: %d)', size(clicks,1)));
        drawnow;
    end

    function onKey(~, evt)
        if strcmp(evt.Key, 'return'), uiresume(hFig); end
    end
end
