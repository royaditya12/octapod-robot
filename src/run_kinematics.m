%% =========================================================
%  run_kinematics.m
%  Forward Kinematics, Jacobian, and Analytical IK for one leg
%  Each leg: 3-DOF (hip-yaw θ1, hip-pitch θ2, knee θ3)
%  DH-style chain:  coxa (L1) → femur (L2) → tibia (L3)
%% =========================================================
function run_kinematics(p)

L1=p.L1; L2=p.L2; L3=p.L3;

%% ── 1. Forward Kinematics (one representative leg) ───────
fprintf('  FK: sweeping joint space ...\n');

% θ = [θ1, θ2, θ3]  (rad)
q_test = [0, -pi/4, pi/3];
[pos, J] = leg_FK(q_test, L1, L2, L3);
fprintf('  Test pose q=[0, -45°, 60°]  →  foot pos = [%.4f, %.4f, %.4f] m\n', pos);

%% ── 2. Workspace Plot ─────────────────────────────────────
th1_v = linspace(-pi/2, pi/2, 20);
th2_v = linspace(-pi/3, pi/3, 20);
th3_v = linspace(0, 2*pi/3, 20);

pts = zeros(3, numel(th1_v)*numel(th2_v)*numel(th3_v));
k = 0;
for a = th1_v
    for b = th2_v
        for c = th3_v
            k = k+1;
            pts(:,k) = leg_FK([a,b,c], L1, L2, L3);
        end
    end
end

figure('Name','Leg Workspace','Color','k');
scatter3(pts(1,:), pts(2,:), pts(3,:), 1, pts(3,:), 'filled');
colormap(jet); colorbar;
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('Single Leg Reachable Workspace','Color','w');
set(gca,'Color','k','XColor','w','YColor','w','ZColor','w');
grid on; axis equal;

%% ── 3. Analytical IK ─────────────────────────────────────
fprintf('  IK test: recover q from foot position ...\n');
target = pos;                        % use FK result as IK target
q_ik   = leg_IK(target, L1, L2, L3);
pos_check = leg_FK(q_ik, L1, L2, L3);
err = norm(pos_check - target);
fprintf('  IK error = %.2e m  (should be ~0)\n', err);

%% ── 4. Jacobian & Singularity Check ──────────────────────
fprintf('  Jacobian condition numbers along a path ...\n');
th2_path = linspace(-pi/3, pi/3, 50);
kappa    = zeros(1,50);
for i = 1:50
    [~, Ji] = leg_FK([0, th2_path(i), pi/4], L1, L2, L3);
    kappa(i) = cond(Ji);
end

figure('Name','Jacobian Conditioning','Color','w');
plot(rad2deg(th2_path), kappa, 'b-', 'LineWidth', 2);
xlabel('Hip-pitch θ₂ (deg)'); ylabel('Condition Number κ(J)');
title('Jacobian Conditioning vs. Hip-Pitch Angle');
grid on;

end % ─────────────────────────────────────────────────────

%% ── Helper: Forward Kinematics ───────────────────────────
function [pos, J] = leg_FK(q, L1, L2, L3)
% 3-DOF leg: yaw(q1) then pitch(q2) then pitch(q3)
th1=q(1); th2=q(2); th3=q(3);

% Joint positions (plain geometry)
% Frame: x forward, y left, z up
cx = L1*cos(th1);
cy = L1*sin(th1);
cz = 0;

% After coxa, the femur swings in the plane defined by th1 + pitch th2
fx = cx + L2*cos(th1)*cos(th2);
fy = cy + L2*sin(th1)*cos(th2);
fz = cz - L2*sin(th2);

% After femur, tibia adds th3 (relative to femur direction)
tx = fx + L3*cos(th1)*cos(th2+th3);
ty = fy + L3*sin(th1)*cos(th2+th3);
tz = fz - L3*sin(th2+th3);

pos = [tx; ty; tz];

if nargout > 1
    % Numerical Jacobian (3×3)
    eps_j = 1e-7;
    J = zeros(3,3);
    for i = 1:3
        dq      = zeros(1,3);
        dq(i)   = eps_j;
        p2      = leg_FK_pos(q+dq, L1, L2, L3);
        J(:,i)  = (p2 - pos) / eps_j;
    end
end
end

function pos = leg_FK_pos(q, L1, L2, L3)
th1=q(1); th2=q(2); th3=q(3);
tx = L1*cos(th1) + L2*cos(th1)*cos(th2) + L3*cos(th1)*cos(th2+th3);
ty = L1*sin(th1) + L2*sin(th1)*cos(th2) + L3*sin(th1)*cos(th2+th3);
tz =             - L2*sin(th2)           - L3*sin(th2+th3);
pos = [tx;ty;tz];
end

%% ── Helper: Analytical IK ────────────────────────────────
function q = leg_IK(pos, L1, L2, L3)
% Analytical 3-DOF IK
x=pos(1); y=pos(2); z=pos(3);

% yaw
th1 = atan2(y, x);

% project onto sagittal plane
r  = sqrt(x^2 + y^2) - L1;   % horizontal reach after coxa
h  = -z;                       % height (positive down for climbing)
D  = (r^2 + h^2 - L2^2 - L3^2) / (2*L2*L3);
D  = max(-1, min(1, D));       % clamp for numerical safety

th3 = atan2(-sqrt(1-D^2), D); % elbow-down
th2 = atan2(h, r) - atan2(L3*sin(th3), L2+L3*cos(th3));

q = [th1, th2, th3];
end