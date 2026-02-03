% units: m, s

% CURRENT CONSIDERATIONS: 
% moving sideways (parallel to the hub) - not done yet
% will prob need a different sim to input best horizontal exit velocity and
% then correct heading
% make it account for that

clear; clc;
% constants n stuff
g = 9.81;               
rho = 1.225; % not determined yet          
Cd = 0.47; % not determined             
r = 0.075;  % dont remember lol           
mass = 0.27;  % dont remember lol           
A = pi * r^2;  % dont remember lol           
k = 0.5 * rho * Cd * A; 

shooterHeightPerDegree = 0.11009174311;  
targetZ = 2.0066;  
latency = 0.06;% 60ms, prob going to be around 100-200ms

% stuff that varies
distanceRange = 0.5:0.5:7.0; 
VelocityRange  = -5.0:1.0:5.0; %pos is towards goal


[DIST_GRID, VEL_GRID] = meshgrid(distanceRange, VelocityRange);
OPT_SPEED = zeros(size(DIST_GRID));
OPT_ANGLE = zeros(size(DIST_GRID));


% loop 1 distance; loop 2 velocity; loop 3 is to find optimal 
for dinstanceIndex = 1:length(distanceRange)
    for velocityIndex = 1:length(VelocityRange)
        
        curr_dist = distanceRange(dinstanceIndex);
        curr_vel  = VelocityRange(velocityIndex);
        
        % latency adjust
        effective_dist = curr_dist - (curr_vel * latency);
        effective_target = [effective_dist, targetZ];
        
        % find best speed and angle
        test_angles = 50:1:77.25; % should we keep in rad or degrees? also how far can shooter move
        test_speeds = 4:0.2:16;     
        best_error = inf;
        best_v = 0;
        best_a = 0;
        
        for angle = test_angles
            for v0 = test_speeds
                theta_rad = deg2rad(angle);
                
                % field-relative velocity at launch
                vx0 = (v0 * cos(theta_rad)) + curr_vel; 
                vz0 = v0 * sin(theta_rad);
                
                initial_state = [0, (shooterHeightPerDegree * (angle-50) + 0.5334), vx0, vz0];
                
                % apparently this should just work for ball trajectory
                tspan = [0 2.5];
                opts = odeset('Events', @(t,s) hit_target_event(t, s, effective_target));
                [~, state] = ode45(@(t, s) ball_physics(t, s, k, mass, g), tspan, initial_state, opts);
                
                % determines how good it was
                final_pos = state(end, 1:2);
                error = norm(final_pos - effective_target);
                
                if error < best_error
                    best_error = error;
                    best_v = v0;
                    best_a = angle;
                end
            end
        end
        
        % Save the optimal setpoints for this condition
        OPT_SPEED(velocityIndex, dinstanceIndex) = best_v;
        OPT_ANGLE(velocityIndex, dinstanceIndex) = best_a;
    end
end


% helper functions
function ds = ball_physics(~, s, k, m, g)
    v = sqrt(s(3)^2 + s(4)^2);
    ax = -(k/m) * v * s(3);
    az = -g - (k/m) * v * s(4);
    ds = [s(3); s(4); ax; az];
end

function [value, isterminal, direction] = hit_target_event(~, s, target)
    % Trigger event when ball crosses target distance plane
    value = [s(1) - target(1); s(2)]; 
    isterminal = [1; 1];
    direction = [1; -1];
end