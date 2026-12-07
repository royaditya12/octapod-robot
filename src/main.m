%% =========================================================
%  OCTOPOD CLIMBING SPIDER ROBOT — MASTER SIMULATION SCRIPT
%  Covers: FK/IK, Configuration Space, Dynamics, Visualization
%  Deadline: 06/03/26
%% =========================================================
clear; clc; close all;

fprintf('===== OCTOPOD ROBOT SIMULATION =====\n\n');

%% ── ROBOT PARAMETERS ──────────────────────────────────────
p = struct();
p.N_legs     = 8;          % octopod
p.dof        = 3;          % DOF per leg (hip-yaw, hip-pitch, knee)
p.L1         = 0.08;       % coxa  length  [m]
p.L2         = 0.12;       % femur length  [m]
p.L3         = 0.10;       % tibia length  [m]
p.mass       = 2.5;        % total robot mass [kg]
p.g          = 9.81;       % gravity [m/s^2]
p.mu         = 0.8;        % friction coefficient
p.S_mu       = 1.5;        % safety factor (shrunken friction cone)
p.F_adh      = 15;         % adhesion force per foot [N]
p.tau_max    = 3.0;        % max joint torque [Nm]
p.tau_min    = -3.0;

% Body frame attachment points (leg root positions relative to CoM)
% Arranged symmetrically: 4 on each side
ang = linspace(-60, 60, 4);   % [deg] lateral spread per side
p.body_radius = 0.10;          % [m]
roots = zeros(3, 8);
for i = 1:4
    roots(:,i)   = [cosd(ang(i)); -sind(ang(i)); 0] * p.body_radius;
    roots(:,i+4) = [cosd(ang(i));  sind(ang(i)); 0] * p.body_radius;
end
p.leg_roots = roots;

%% ── RUN MODULES ───────────────────────────────────────────
fprintf('[1] Forward/Inverse Kinematics ...\n');
run_kinematics(p);

fprintf('[2] Configuration Space ...\n');
run_config_space(p);

% fprintf('[3] Force Distribution Optimization ...\n');
% run_force_distribution(p);

fprintf('[4] Stiffness Model (VJM) ...\n');
run_stiffness(p);

fprintf('[5] Full Body Visualization ...\n');
run_visualization(p);

fprintf('\n===== ALL SIMULATIONS COMPLETE =====\n');