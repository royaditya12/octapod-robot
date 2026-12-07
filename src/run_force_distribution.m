%% =========================================================
%  run_force_distribution.m
%  Solves contact force distribution via Quadratic Programming
%  Implements Newton-Euler equilibrium + shrunken friction cone
%  Requires: Optimization Toolbox (quadprog)
%% =========================================================
function run_force_distribution(p)

N   = p.N_legs;
m   = p.mass;
g_v = [0; 0; -p.g];          % gravity in world frame
mu  = p.mu / p.S_mu;         % effective mu (shrunken cone)
F_adh = p.F_adh;

%% ── Foot positions (stance: all 8 feet on a vertical wall) ──
% Wall is at x = const; wall normal = [1;0;0]
% Foot positions placed in yz-plane around body centre
foot_z = 0.12 * [-1 -1 -1 -1  1  1  1  1];
foot_y = p.body_radius * [sind(-60) sind(-20) sind(20) sind(60) ...
                           sind(-60) sind(-20) sind(20) sind(60)];
foot_pos = zeros(3, N);
for i = 1:N
    foot_pos(:,i) = [0.18; foot_y(i); foot_z(i)];
end

n_wall = [1; 0; 0];   % surface normal (pointing toward robot)

%% ── Build Grasp Matrix G (6 × 3N) ───────────────────────
% [I3; skew(pi)] stacked for each foot
G = zeros(6, 3*N);
for i = 1:N
    cols = (i-1)*3+1 : i*3;
    Pi   = skew(foot_pos(:,i));
    G(:,cols) = [eye(3); Pi];
end

%% ── QP: minimise ||f||²_Q  s.t.  Gf = W_ext, f ∈ cone ───
W_ext = [-m*g_v; zeros(3,1)];   % external wrench (gravity)

% --- Equality: Newton-Euler equilibrium ---
Aeq = G;
beq = W_ext;

% --- Inequality: friction cone per foot ---
% |f_y|, |f_z| ≤ mu*(f_x + F_adh)  →  linearised as 4 constraints/foot
n_var = 3*N;
A_ineq = zeros(4*N, n_var);
b_ineq = zeros(4*N, 1);
for i = 1:N
    ix = (i-1)*3+1;   % f_x (normal)
    iy = ix+1;        % f_y (tangential)
    iz = ix+2;        % f_z (tangential)
    row = (i-1)*4+1;
    %  f_y - mu*f_x ≤  mu*F_adh
    A_ineq(row,   [ix,iy]) = [-mu,  1];  b_ineq(row)   =  mu*F_adh;
    A_ineq(row+1, [ix,iy]) = [-mu, -1];  b_ineq(row+1) =  mu*F_adh;
    %  f_z - mu*f_x ≤  mu*F_adh
    A_ineq(row+2, [ix,iz]) = [-mu,  1];  b_ineq(row+2) =  mu*F_adh;
    A_ineq(row+3, [ix,iz]) = [-mu, -1];  b_ineq(row+3) =  mu*F_adh;
end

% Bounds: normal force ≥ 0 (can only push/adhere, not pull beyond F_adh)
lb = repmat([-F_adh; -Inf; -Inf], N, 1);
ub = repmat([  Inf;   Inf;  Inf], N, 1);

% Cost: minimise sum of squared forces
Q_cost = eye(n_var);
f_cost = zeros(n_var, 1);

opts = optimoptions('quadprog','Display','off');
[f_opt, cost, exitflag] = quadprog(Q_cost, f_cost, A_ineq, b_ineq, ...
                                    Aeq, beq, lb, ub, [], opts);

if exitflag == 1
    fprintf('  QP converged. Total cost J = %.4f\n', cost);
else
    warning('  QP did not converge (exitflag=%d)', exitflag);
end

%% ── Safety factor ────────────────────────────────────────
S_vals = zeros(1, N);
for i = 1:N
    ix = (i-1)*3+1;
    fn  = f_opt(ix);
    ft  = norm(f_opt(ix+1:ix+2));
    if ft > 1e-6
        S_vals(i) = mu*(fn + F_adh) / ft;
    else
        S_vals(i) = Inf;
    end
end
fprintf('  Min safety factor across feet: %.3f\n', min(S_vals(isfinite(S_vals))));

%% ── Visualise forces ─────────────────────────────────────
figure('Name','Contact Force Distribution');
subplot(1,2,1);
Fx = f_opt(1:3:end); Fy = f_opt(2:3:end); Fz = f_opt(3:3:end);
Fmag = vecnorm([Fx,Fy,Fz],2,2);

bar(1:N, [Fx, Fy, Fz, Fmag]);
legend('F_x (normal)','F_y (tang)','F_z (tang)','|F|','Location','best');
xlabel('Foot Index'); ylabel('Force (N)');
title('Optimal Contact Force Distribution');
grid on;

subplot(1,2,2);
% Draw friction cones for each foot (2-D projection fy-fz plane)
hold on;
theta_c = linspace(0,2*pi,60);
r_cone  = mu * (max(Fx)+F_adh);
xc = r_cone*cos(theta_c);
yc = r_cone*sin(theta_c);
plot(xc, yc, 'r--', 'LineWidth', 2, 'DisplayName', 'Friction Cone Limit');
for i = 1:N
    plot(Fy(i), Fz(i), 'bo', 'MarkerSize', 8, 'MarkerFaceColor','b');
end
xlabel('F_y (N)'); ylabel('F_z (N)');
title('Tangential Forces vs. Shrunken Friction Cone');
axis equal; grid on;
legend('Cone boundary','Foot forces','Location','best');

sgtitle('Force Distribution Optimisation (QP)','FontSize',13,'FontWeight','bold');

end % ─────────────────────────────────────────────────────

function S = skew(v)
S = [ 0,   -v(3),  v(2);
      v(3),  0,   -v(1);
     -v(2),  v(1),  0  ];
end