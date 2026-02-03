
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

curr_vel = 3;
curr_dist = 5;
v0 = 3;

effective_dist = curr_dist - (curr_vel * latency);
effective_target = [effective_dist, targetZ];

theta_rad = deg2rad(12);

                
% field-relative velocity at launch
vx0 = (v0 * cos(theta_rad)) + curr_vel; 
vz0 = v0 * sin(theta_rad);

initial_state = [0, (0.5334), vx0, vz0];

% apparently this should just work for ball trajectory
tspan = linspace(0,4,25);
opts = odeset('Events', @(t,s) hit_target_event(t, s, effective_target));
[t, state] = ode45(@(t, s) ball_physics(t, s, k, mass, g), tspan, initial_state, opts);
% sol = solve(f, tspan);

% determines how good it was
final_pos = state(end, 1:2);

% figure
% title("Motion");
hold on
disp('Hello, world!');
scatter(state(:,1), state(:,2), 'filled')
hold off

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