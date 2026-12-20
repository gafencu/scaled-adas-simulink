% Lists visible ROS 2 topics and checks that LiDAR, IMU and camera messages arrive.

clear; clc;
warning('off', 'all');

node = ros2node("/sensor_check_node", 0);
fprintf('Waiting for discovery...\n');
pause(3);

fprintf('\nros2 topic list:\n');
ros2 topic list
fprintf('\n');

probe(node, "LiDAR",  "/scan",         "sensor_msgs/LaserScan");

fprintf('\nIMU topics:\n');
imuTopics = ["/bno055/imu", "/imu", "/imu/data", "/bno055/imu/data", ...
             "/bno055/imu_raw", "/imu/data_raw"];
imuFound = false;
for t = imuTopics
    if probe(node, "IMU", t, "sensor_msgs/Imu")
        imuFound = true;
        fprintf('  IMU topic: %s\n', t);
        break;
    end
end

probe(node, "Camera", "/image_raw/compressed", "sensor_msgs/CompressedImage");

fprintf('\n');
if ~imuFound
    fprintf('No IMU message received (check the BNO055 node on the Pi and the Zenoh bridge).\n');
else
    fprintf('IMU data received.\n');
end

clear node;

function ok = probe(node, label, topic, type)
    ok = false;
    try
        sub = ros2subscriber(node, topic, type, ...
            "Reliability","besteffort","Durability","volatile", ...
            "History","keeplast","Depth",1);
        receive(sub, 4);
        fprintf('  [ OK ]  %-7s %-22s  data flowing\n', label, topic);
        ok = true;
    catch e
        fprintf('  [ -- ]  %-7s %-22s  %s\n', label, topic, e.message);
    end
end
