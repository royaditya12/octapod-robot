%% =========================================================
%  run_config_space.m
%  Generates and visualises the configuration space for one leg
%  Shows: (i) free vs. self-collision regions in (θ2,θ3) slice
%         (ii) reachability map in the sagittal plane
%         (iii) joint limit boundaries
%% =========================================================
function run_config_space(p)

L1=p.L1; L2=p.L2; L3=p.L3;

%% ── Joint Limits ─────────────────────────────────────────
lim = struct();
lim.th1 = [-pi/2,  pi/2];   % hip yaw
lim.th2 = [-pi/3,  pi/3];   % hip pitch
lim.th3 = [  0,  2*pi/3];   % knee

res = 100;  % grid resolution

%% ── 1. C-Space Slice: θ2 vs θ3 (θ1=0) ──────────────────
th2v = linspace(lim.th2(1), lim.th2(2), res);
th3v = linspace(lim.th3(1), lim.th3(2), res);
[TH2, TH3] = meshgrid(th2v, th3v);

% Feasibility: foot must be below body (z<0) and within joint limits
FEAS = zeros(res, res);
for i = 1:res
    for j = 1:res
        q  = [0, TH2(i,j), TH3(i,j)];
        fp = leg_FK_pos(q, L1, L2, L3);
        % Feasible if foot z ≤ 0 (below body plane) and not self-colliding
        reach = sqrt(fp(1)^2 + fp(2)^2);
        if fp(3) <= 0 && reach >= L1*0.5
            FEAS(i,j) = 1;
        end
    end
end

figure('Name','Configuration Space','Position',[100 100 1300 500]);
subplot(1,3,1);
imagesc(rad2deg(th2v), rad2deg(th3v), FEAS);
colormap([0.15 0.15 0.15; 0.2 0.7 0.3]);
xlabel('θ₂ — Hip Pitch (deg)'); ylabel('θ₃ — Knee (deg)');
title({'C-Space Slice (θ₁ = 0°)';'Green = Feasible'});
axis xy; grid on;
cb = colorbar; cb.Ticks=[0,1]; cb.TickLabels={'Infeasible','Feasible'};

%% ── 2. Reachability Map: sagittal plane (x-z) ────────────
th2v2 = linspace(lim.th2(1), lim.th2(2), 60);
th3v2 = linspace(lim.th3(1), lim.th3(2), 60);
rx = []; rz = [];
for a = th2v2
    for b = th3v2
        fp = leg_FK_pos([0, a, b], L1, L2, L3);
        rx(end+1) = fp(1); %#ok
        rz(end+1) = fp(3); %#ok
    end
end

subplot(1,3,2);
scatter(rx, rz, 4, 'filled', 'MarkerFaceAlpha', 0.4);
xlabel('x (m)'); ylabel('z (m)');
title('Sagittal Reachability Map (θ₁=0°)');
axis equal; grid on;
xline(0,'k--','Body'); yline(0,'r--','Ground Plane');
legend('Foot positions','Body','Ground','Location','best');

%% ── 3. C-Space: all 3 joints — scatter of FK end-points ──
N_samp = 8000;
th1s = lim.th1(1) + diff(lim.th1)*rand(N_samp,1);
th2s = lim.th2(1) + diff(lim.th2)*rand(N_samp,1);
th3s = lim.th3(1) + diff(lim.th3)*rand(N_samp,1);

pts = zeros(N_samp,3);
for k = 1:N_samp
    pts(k,:) = leg_FK_pos([th1s(k),th2s(k),th3s(k)], L1,L2,L3)';
end

subplot(1,3,3);
scatter3(pts(:,1), pts(:,2), pts(:,3), 3, pts(:,3), 'filled');
colormap(gca, jet); colorbar;
xlabel('x (m)'); ylabel('y (m)'); zlabel('z (m)');
title('3-D Reachable Workspace (8k random samples)');
grid on; axis equal; view(45,30);

sgtitle('Leg Configuration Space Analysis','FontSize',14,'FontWeight','bold');

%% ── 4. Joint-Limit Boundary Visualization ────────────────
figure('Name','Joint Limits');
lims_lo = [lim.th1(1), lim.th2(1), lim.th3(1)];
lims_hi = [lim.th1(2), lim.th2(2), lim.th3(2)];
names = {'\theta_1 (Hip Yaw)','\theta_2 (Hip Pitch)','\theta_3 (Knee)'};
colors = {'b','r','g'};

hold on;
for i = 1:3
    yline(rad2deg(lims_lo(i)), [colors{i} '--'], ['Min ' names{i}]);
    yline(rad2deg(lims_hi(i)), [colors{i} '-'],  ['Max ' names{i}]);
end
ylim([-120,120]);
xlabel('Joint Index'); ylabel('Angle (deg)');
title('Joint Limit Boundaries');
legend show; grid on;

end % ─────────────────────────────────────────────────────

function pos = leg_FK_pos(q, L1, L2, L3)
th1=q(1); th2=q(2); th3=q(3);
tx = L1*cos(th1) + L2*cos(th1)*cos(th2) + L3*cos(th1)*cos(th2+th3);
ty = L1*sin(th1) + L2*sin(th1)*cos(th2) + L3*sin(th1)*cos(th2+th3);
tz =             - L2*sin(th2)           - L3*sin(th2+th3);
pos = [tx;ty;tz];
end