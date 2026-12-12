function [p_match_2,v,a,wp_idx,stage_,t,p_match,d,wp_approach_out,is_approach,wp_idx_app,stage_app] = ...
    wpnavMatchSim(waypoints, vel_d, num_wp, wp_radius, wp_idx, stage_, p, V_Kg, p_ahead, ...
    e_pos_max, wp_approach, is_approach, wp_idx_app, stage_app )
% wpnavMatchSim is called from the Simulink block "Waypoint Navigation"
% from wpnav_lib
% It calls wpnavMatch and handles the waypoint navigation states

% Disclaimer:
%   SPDX-License-Identifier: GPL-3.0-only
% 
%   Copyright (C) 2024-2026 Yannic Beyer
%   Copyright (C) 2024-2026 TU Braunschweig, Institute of Flight Guidance
% *************************************************************************

a = zeros(3,1,superiorfloat(waypoints));
v = zeros(3,1,superiorfloat(waypoints));
% Re-use of wp_approach causes data type error in the first run in
% Simulink. That is why a new variable is used.
wp_approach_out = zeros(3,5,superiorfloat(waypoints));
wp_approach_out(:) = wp_approach;

num_wp = max(num_wp,2);

if is_approach
    [p_match,wp_idx_app,stage_app,t,d] = wpnavMatch(wp_approach_out,wp_radius,wp_idx_app,stage_app,p);
    [p_match_2,wp_idx_app_2,stage_app_2,t_2,d_2] = wpnavMatch(wp_approach_out,wp_radius,wp_idx_app,stage_app,p_ahead);
    stage_2 = stage_;
    wp_idx_2 = wp_idx;
    stage_tmp = stage_;
    wp_idx_tmp = wp_idx;
else
    [p_match,wp_idx_tmp,stage_tmp,t,d] = wpnavMatch(waypoints(:,1:num_wp),wp_radius,wp_idx,stage_,p);
    [p_match_2,wp_idx_2,stage_2,t_2,d_2] = wpnavMatch(waypoints(:,1:num_wp),wp_radius,wp_idx,stage_,p_ahead);
    stage_app_2 = stage_app;
    wp_idx_app_2 = wp_idx_app;
end


e_pos = norm(p_match-p,2);
if e_pos > e_pos_max
    dir_next_wp = waypoints(:,wp_idx) - p;
    dist_next_wp = norm( dir_next_wp );
    flight_dir = divideFinite( V_Kg, norm(V_Kg,2) );
    angle_next_wp = acosReal( divideFinite( dot( dir_next_wp(1:3), flight_dir(1:3) ), norm(dir_next_wp,2)*norm(flight_dir,2) ) );
    if angle_next_wp < 0.5 && dist_next_wp < wp_radius
        dist_app_wp = 0.5 * dist_next_wp;
    else
        dist_app_wp = 1.2*wp_radius;
    end
    wp_approach_out(:,1) = p - flight_dir * 1 * dist_app_wp;
    wp_approach_out(:,2) = p + flight_dir * 1 * dist_app_wp;
    wp_approach_out(:,3) = waypoints(:,wp_idx);
    if wp_idx == num_wp-1
        wp_approach_out(:,4) = waypoints(:,wp_idx);
        wp_approach_out(:,5) = waypoints(:,1);
    elseif wp_idx == num_wp
        wp_approach_out(:,4) = waypoints(:,1);
        wp_approach_out(:,5) = waypoints(:,2);
    else
        wp_approach_out(:,4) = waypoints(:,wp_idx+1);
        wp_approach_out(:,5) = waypoints(:,wp_idx+2);
    end
    is_approach(:) = 1;
    wp_idx_app(:) = 2;
    stage_app(:) = 1;
    [p_match,wp_idx_app,stage_app,t,d] = wpnavMatch(wp_approach_out,wp_radius,wp_idx_app,stage_app,p);
    [p_match_2,wp_idx_app_2,stage_app_2,t_2,d_2] = wpnavMatch(wp_approach_out,wp_radius,wp_idx_app,stage_app,p_ahead);
    stage_2 = stage_;
    wp_idx_2 = wp_idx;
else
    wp_idx = wp_idx_tmp;
    stage_ = stage_tmp;
end
if (wp_idx_app == 4 && stage_app == 1) || wp_idx_app == 5
    wp_idx_app(:) = 2;
    is_approach(:) = 0;
    wp_idx_new = wp_idx + 1;
    stage_(:) = 1;
    [p_match,wp_idx,stage_,t,d] = wpnavMatch(waypoints(:,1:num_wp),wp_radius,wp_idx_new,stage_,p);
    % If there is no straight line, avoid duplicate wp_idx increment
    if wp_idx ~= wp_idx_new
        [p_match,wp_idx,stage_,t,d] = wpnavMatch(waypoints(:,1:num_wp),wp_radius,wp_idx_new-1,stage_,p);
    end
    [p_match_2,wp_idx_2,stage_2,t_2,d_2] = wpnavMatch(waypoints(:,1:num_wp),wp_radius,wp_idx,stage_,p_ahead);
    stage_app_2 = stage_app;
    wp_idx_app_2 = wp_idx_app;
end


prev_wp_idx = wp_idx-1;
if prev_wp_idx <= 0
    prev_wp_idx(:) = num_wp;
end
if stage_ == 0
    V_K = vel_d(prev_wp_idx);
else
    V_K = vel_d(prev_wp_idx) + (vel_d(wp_idx)-vel_d(prev_wp_idx)) * t; %sqrtReal(t);
end

if (stage_2 == 0 && ~is_approach) || (stage_app_2 == 0 && is_approach)
    if ~is_approach
        if wp_idx_2 > 2
            waypoints3x3 = waypoints(:,wp_idx_2-2:wp_idx_2);
        elseif wp_idx_2 == 2
            waypoints3x3 = waypoints(:,[num_wp,1,2]);
        else
            waypoints3x3 = waypoints(:,[num_wp-1,num_wp,1]);
        end
    else
        if wp_idx_app_2 > 2
            waypoints3x3 = wp_approach_out(:,wp_idx_app_2-2:wp_idx_app_2);
        elseif wp_idx_app_2 == 2
            waypoints3x3 = wp_approach_out(:,[end,1,2]);
        else
            waypoints3x3 = wp_approach_out(:,[end-1,end,1]);
        end
    end
    circ_seg = wpnavCircSeg(waypoints3x3,wp_radius);
    v(:) = wpnavCircSegGetVel(circ_seg,t_2,V_K);
    a(:) = wpnavCircSegGetAcc(circ_seg,t_2,V_K);
% elseif (stage_2 == 1 && ~is_approach) || (stage_app_2 == 1 && is_approach)
else
    if ~is_approach
        if wp_idx_2 > 1
            wp1 = waypoints(:,wp_idx_2-1);
            wp2 = waypoints(:,wp_idx_2);
        else
            wp1 = waypoints(:,num_wp);
            wp2 = waypoints(:,1);
        end
    else
        if wp_idx_app_2 > 1
            wp1 = wp_approach_out(:,wp_idx_app_2-1);
            wp2 = wp_approach_out(:,wp_idx_app_2);
        else
            wp1 = wp_approach_out(:,end-1);
            wp2 = wp_approach_out(:,1);
        end
    end
    v(:) = wpnavLineGetVel(wp1,wp2,V_K);
end

end