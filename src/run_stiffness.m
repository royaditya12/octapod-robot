%% =========================================================
%  run_stiffness.m
%  Virtual Joint Method (VJM) stiffness modelling
%  Builds whole-body stiffness matrix A and predicts CoM deflection
%  under gravity wrench on a vertical wall
%% =========================================================
function run_stiffness(p)

N = p.N_legs;
L1=p.L1; L2=p.L2; L3=p.L3;
m = p.mass; g = p.g;

% Joint stiffness values [N·m/rad] — chosen for realism
k_vals = [80, 60, 40];   % [hip-yaw, hip-pitch, knee]
k_diag = diag(k_vals);   % 3×3 diagonal joint stiffness

%% ── Stance configuration (neutral pose on wall) ──────────
% All feet on wall (x-plane), symmetric neutral angles
q_stance = [0, -pi/6, pi/4];   % same for every leg

%% ── Compute per-leg stiffness matrix K_i ─────────────────
% K_i = (J_i * k^-1 * J_i')^-1
K_legs = zeros(3, 3, N);
J_legs = zeros(3, 3, N);  % store Jacobians
foot_pos = zeros(3, N);

for i = 1:N
    % Rotate stance q by leg attachment angle around z-axis
    phi = (i-1) * (2*pi/N);
    q_i = q_stance;
    q_i(1) = q_i(1) + phi;    % add yaw offset per leg

    [fp, Ji] = leg_FK_full([q_i(1),q_i(2),q_i(3)], L1, L2, L3);
    foot_pos(:,i) = fp + p.leg_roots(:,i);

    J_legs(:,:,i) = Ji;
    K_legs(:,:,i) = (Ji * (k_diag \ eye(3)) * Ji')^(-1);
end

%% ── Whole-Body Stiffness Matrix A (6×6) ──────────────────
A = zeros(6,6);
for i = 1:N
    Ki = K_legs(:,:,i);
    Pi = skew(foot_pos(:,i));
    block = [Ki,      Ki*Pi';
             Pi*Ki,   Pi*Ki*Pi'];
    A = A + block;
end

fprintf('  Whole-body stiffness matrix eigenvalues:\n');
ev = sort(eig(A));
for e = ev'
    fprintf('    λ = %8.2f\n', e);
end

%% ── CoM deflection under gravity (wall scenario) ─────────
% External wrench = gravity + zero moment
W_ext = [0; 0; -m*g; 0; 0; 0];   % [F; M]

% Include leg wrench contributions (pre-loaded adhesion)
W_leg_sum = zeros(6,1);
for i = 1:N
    f_adh = [p.F_adh; 0; 0];    % adhesion along wall normal
    W_leg_sum = W_leg_sum + [f_adh; cross(foot_pos(:,i), f_adh)];
end

RHS = W_ext + W_leg_sum;
if rank(A) == 6
    delta_COM = A \ RHS;
else
    delta_COM = pinv(A) * RHS;
    warning('  A is rank-deficient; using pseudoinverse');
end

fprintf('  CoM deflection under gravity (+ adhesion preload):\n');
fprintf('    Δx=%.4f mm  Δy=%.4f mm  Δz=%.4f mm\n', ...
        delta_COM(1)*1e3, delta_COM(2)*1e3, delta_COM(3)*1e3);
fprintf('    Δφx=%.4f mrad  Δφy=%.4f mrad  Δφz=%.4f mrad\n', ...
        delta_COM(4)*1e3, delta_COM(5)*1e3, delta_COM(6)*1e3);

%% ── Visualise: Stiffness Ellipsoid (3-D translational) ───
A_trans = A(1:3,1:3);
[V, D] = eig(A_trans);
semi = 1 ./ sqrt(diag(D));   % compliance ellipsoid semi-axes

[sx,sy,sz] = sphere(40);
% Scale each axis by compliance
E = V * diag(semi) * [sx(:), sy(:), sz(:)]';
ex = reshape(E(1,:), size(sx));
ey = reshape(E(2,:), size(sy));
ez = reshape(E(3,:), size(sz));

figure('Name','Stiffness Ellipsoid');
surf(ex*1e3, ey*1e3, ez*1e3, 'FaceAlpha', 0.4, 'EdgeColor','none', ...
     'FaceColor','cyan');
hold on;
% Principal axes
for k = 1:3
    ax_v = V(:,k)*semi(k)*1e3;
    quiver3(0,0,0, ax_v(1),ax_v(2),ax_v(3), 0, 'LineWidth',2);
end
xlabel('x (mm)'); ylabel('y (mm)'); zlabel('z (mm)');
title('Translational Compliance Ellipsoid (VJM)');
axis equal; grid on; view(30,25);

%% ── Sensitivity: stiffness vs. knee angle ────────────────
th3_range = linspace(0.1, 2*pi/3, 40);
A_norm    = zeros(1,40);
for ii = 1:40
    Atmp = zeros(6,6);
    for i = 1:N
        phi = (i-1)*(2*pi/N);
        [fp, Ji] = leg_FK_full([phi, -pi/6, th3_range(ii)], L1, L2, L3);
        Ki = (Ji*(k_diag\eye(3))*Ji')^(-1);
        Pi = skew(fp + p.leg_roots(:,i));
        Atmp = Atmp + [Ki, Ki*Pi'; Pi*Ki, Pi*Ki*Pi'];
    end
    A_norm(ii) = norm(Atmp,'fro');
end

figure('Name','Stiffness vs. Knee Angle');
plot(rad2deg(th3_range), A_norm, 'r-', 'LineWidth', 2);
xlabel('Knee Angle θ₃ (deg)'); ylabel('||A||_F  (Whole-body stiffness)');
title('Whole-Body Stiffness vs. Knee Configuration');
grid on;

end % ─────────────────────────────────────────────────────

function [pos, J] = leg_FK_full(q, L1, L2, L3)
th1=q(1); th2=q(2); th3=q(3);
tx = L1*cos(th1) + L2*cos(th1)*cos(th2) + L3*cos(th1)*cos(th2+th3);
ty = L1*sin(th1) + L2*sin(th1)*cos(th2) + L3*sin(th1)*cos(th2+th3);
tz =             - L2*sin(th2)           - L3*sin(th2+th3);
pos = [tx;ty;tz];
if nargout>1
    eps_j=1e-7; J=zeros(3,3);
    for i=1:3
        dq=zeros(1,3); dq(i)=eps_j;
        p2=leg_FK_full(q+dq,L1,L2,L3);
        J(:,i)=(p2-pos)/eps_j;
    end
end
end

function S = skew(v)
S=[0,-v(3),v(2);v(3),0,-v(1);-v(2),v(1),0];
end