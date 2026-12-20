% Vehicle geometry. Vehicle frame: origin at the front-axle centre on the ground,
% x forward, y left, z up (rear axle at x = -wheelbase). Lengths in m, angles in deg.

function vp = Vehicle_Params()

vp.lidar_yaw_offset_deg = 0;    % scan rotation so that forward = 0 deg
vp.lidar_fov_deg = 180;         % rear half blocked by the body

vp.wheelbase_m       = 0.275;
vp.track_width_m     = 0.245;
vp.min_turn_radius_m = 0.500;

vp.max_steer_deg     = rad2deg(atan2(vp.wheelbase_m, vp.min_turn_radius_m)); % 28.8 deg
vp.max_curvature     = 1 / vp.min_turn_radius_m;

vp.lidar_x_m  =  0.070;
vp.lidar_y_m  =  0.000;
vp.lidar_z_m  =  0.057;
vp.camera_x_m = -0.026;
vp.camera_y_m =  0.000;
vp.camera_z_m =  0.050;

end
