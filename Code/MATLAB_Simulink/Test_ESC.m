function Test_ESC(levels, holdS)
% Steps the throttle on /cmd_drive (15 Hz, neutral between steps). Wheels off the ground, model stopped.
if nargin < 1 || isempty(levels), levels = 1520:10:1620; end
if nargin < 2 || isempty(holdS),  holdS  = 2; end
NEUTRAL = 1500; STEER = 1500; DT = 1/15;

node = ros2node('/esc_test', 0);
pub  = ros2publisher(node, '/cmd_drive', 'std_msgs/Int32MultiArray');
msg  = ros2message(pub);
cleanupObj = onCleanup(@() sendFor(pub, msg, NEUTRAL, STEER, 1.0, DT));

fprintf('Arming: neutral %d us for 3 s...\n', NEUTRAL);
sendFor(pub, msg, NEUTRAL, STEER, 3, DT);
for thr = levels
    fprintf('  throttle %d us for %.1f s\n', thr, holdS);
    sendFor(pub, msg, thr, STEER, holdS, DT);
    sendFor(pub, msg, NEUTRAL, STEER, 1.0, DT);
end
fprintf('Steering check: left / right / centre...\n');
sendFor(pub, msg, NEUTRAL, 1300, 1, DT); sendFor(pub, msg, NEUTRAL, 1700, 1, DT);
sendFor(pub, msg, NEUTRAL, STEER, 1, DT);
fprintf('Done (neutral).\n');
end

function sendFor(pub, msg, thr, steer, durS, DT)
msg.data = int32([thr steer]);
t = tic;
while toc(t) < durS
    send(pub, msg);
    pause(DT);
end
end
