%% =========================================================
%  run_visualization.m
%  (i)  Static 3-D render of octopod on a vertical wall
%  (ii) Animated wave-gait climbing sequence
%  (iii) Orientation change (yaw sweep) visualization
%% =========================================================
function run_visualization(p)

L1=p.L1; L2=p.L2; L3=p.L3;
N=p.N_legs;

%% ── (i) Static Pose: all 8 legs rendered ─────────────────
q_neutral = [0, -pi/6, pi/4];
phi_offsets = linspace(0, 2*pi*(1-1/N), N);

fig1 = figure('Name','Octopod Static Pose — Vertical Wall', ...
              'Position',[50 50 900 700],'Color','k');
ax1  = axes('Parent',fig1,'Color','k','XColor','w','YColor','w','ZColor','w');
hold(ax1,'on'); grid(ax1,'on'); axis(ax1,'equal');
xlabel(ax1,'X (m)'); ylabel(ax1,'Y (m)'); zlabel(ax1,'Z (m)');
title(ax1,'Octopod on Vertical Wall — Neutral Stance','Color','w','FontSize',13);

% Draw wall surface
[wy,wz] = meshgrid(linspace(-0.35,0.35,4), linspace(-0.35,0.35,4));
wx = 0.18*ones(size(wy));
surf(ax1,wx,wy,wz,'FaceAlpha',0.15,'EdgeColor',[0.4 0.4 0.4],...
     'FaceColor',[0.3 0.5 0.8]);

% Draw body (sphere)
[bx,by,bz] = sphere(16);
surf(ax1, bx*0.05, by*0.05, bz*0.05, ...
     'FaceColor',[0.9 0.4 0.1],'EdgeColor','none','FaceAlpha',0.9);

% Draw each leg
colors_leg = lines(N);
for i = 1:N
    ph = phi_offsets(i);
    q_i = [q_neutral(1)+ph, q_neutral(2), q_neutral(3)];
    root = p.leg_roots(:,i);
    draw_leg(ax1, q_i, root, L1, L2, L3, colors_leg(i,:));
end

% Draw adhesion arrows at feet
for i = 1:N
    ph = phi_offsets(i);
    q_i = [q_neutral(1)+ph, q_neutral(2), q_neutral(3)];
    fp  = leg_FK_pos(q_i,L1,L2,L3) + p.leg_roots(:,i);
    quiver3(ax1, fp(1),fp(2),fp(3), -0.04,0,0, 'c', ...
            'LineWidth',1.5,'MaxHeadSize',1,'AutoScale','off');
end
view(ax1, 45, 20);
text(ax1, 0.05,-0.3,-0.28,'← Wall normal','Color','c','FontSize',9);

%% ── (ii) Animated Wave Gait on Wall ──────────────────────
fig2  = figure('Name','Wave Gait Animation','Position',[980 50 800 650],'Color','k');
ax2   = axes('Parent',fig2,'Color','k','XColor','w','YColor','w','ZColor','w');
hold(ax2,'on'); grid(ax2,'on'); axis(ax2,'equal');
xlabel(ax2,'X (m)'); ylabel(ax2,'Y (m)'); zlabel(ax2,'Z (m)');
title(ax2,'Wave Gait — Climbing Up','Color','w','FontSize',13);
view(ax2, 55, 25);

% Wave gait: legs swing in sequence 1→2→3→4→5→6→7→8
n_frames = 80;
step_h   = 0.03;   % step height [m]
stride   = 0.06;   % stride length [m] (in z, climbing up)
body_z   = zeros(1,n_frames);  % body z position over time

% Pre-compute foot z positions
foot_phase = zeros(N, n_frames);
for i = 1:N
    for t = 1:n_frames
        phase_t = mod(t/n_frames - (i-1)/N, 1);
        if phase_t < 1/N
            % Swing phase: sinusoidal lift
            foot_phase(i,t) = sin(pi*phase_t*N) * step_h;
        else
            foot_phase(i,t) = 0;
        end
    end
end

body_z_shift = linspace(0, stride, n_frames);

h_legs = gobjects(N,1);
h_body_sphere = [];
h_wall = [];

% Draw wall once
[wy,wz] = meshgrid(linspace(-0.35,0.35,4),linspace(-0.35,0.55,4));
wx = 0.18*ones(size(wy));
surf(ax2,wx,wy,wz,'FaceAlpha',0.12,'EdgeColor',[0.4 0.4 0.4],...
     'FaceColor',[0.3 0.5 0.8]);

for t = 1:n_frames
    cla(ax2);
    % Redraw wall
    surf(ax2,wx,wy,wz,'FaceAlpha',0.12,'EdgeColor',[0.4 0.4 0.4],...
         'FaceColor',[0.3 0.5 0.8]);

    bz_now = body_z_shift(t);
    body_center = [0;0;bz_now];

    % Body
    [bx,by,bz_s]=sphere(12);
    surf(ax2,bx*0.05,by*0.05,bz_s*0.05+bz_now,...
         'FaceColor',[0.9 0.4 0.1],'EdgeColor','none','FaceAlpha',0.9);

    for i = 1:N
        ph = phi_offsets(i);
        lift = foot_phase(i,t);
        z_off = (i<=4)*(-stride/2) + (i>4)*(stride/2);   % front/rear offset

        % Modify knee angle slightly during swing
        knee_mod = q_neutral(3) + lift*6;
        q_i = [q_neutral(1)+ph, q_neutral(2)-lift*2, knee_mod];
        root = p.leg_roots(:,i) + body_center;

        % Foot extra z shift during swing
        draw_leg(ax2, q_i, root, L1, L2, L3, colors_leg(i,:));

        % Foot dot
        fp = leg_FK_pos(q_i,L1,L2,L3) + root;
        if foot_phase(i,t) > 0.005
            plot3(ax2,fp(1),fp(2),fp(3),'yo','MarkerSize',8,'MarkerFaceColor','y');
        else
            plot3(ax2,fp(1),fp(2),fp(3),'go','MarkerSize',8,'MarkerFaceColor','g');
        end
    end

    xlim(ax2,[-0.3,0.4]); ylim(ax2,[-0.4,0.4]);
    zlim(ax2,[-0.3, stride+0.3]);
    xlabel(ax2,'X'); ylabel(ax2,'Y'); zlabel(ax2,'Z');
    title(ax2,sprintf('Wave Gait Frame %d/%d  (Body z=%.1f cm)', ...
          t,n_frames,bz_now*100),'Color','w');
    drawnow;
    pause(0.03);
end

%% ── (iii) Orientation change: yaw sweep (link colour change) ─
figure('Name','Orientation Sweep','Position',[50 400 700 550],'Color','k');
ax3 = axes('Color','k','XColor','w','YColor','w','ZColor','w');
hold(ax3,'on'); grid(ax3,'on'); axis(ax3,'equal');
xlabel(ax3,'X (m)'); ylabel(ax3,'Y (m)'); zlabel(ax3,'Z (m)');
title(ax3,'Body Orientation Sweep (Yaw)','Color','w','FontSize',13);
view(ax3,60,25);

yaw_range = linspace(-pi/4, pi/4, 30);
for yi = 1:length(yaw_range)
    cla(ax3);
    surf(ax3,wx,wy,wz,'FaceAlpha',0.12,'EdgeColor',[0.4 0.4 0.4],...
         'FaceColor',[0.3 0.5 0.8]);
    yaw = yaw_range(yi);
    Rz = [cos(yaw) -sin(yaw) 0; sin(yaw) cos(yaw) 0; 0 0 1];

    [bx,by,bz_s]=sphere(12);
    surf(ax3,bx*0.05,by*0.05,bz_s*0.05,...
         'FaceColor',[0.9 0.4 0.1],'EdgeColor','none','FaceAlpha',0.9);

    for i = 1:N
        ph = phi_offsets(i) + yaw;
        q_i = [q_neutral(1)+ph, q_neutral(2), q_neutral(3)];
        root = Rz * p.leg_roots(:,i);
        draw_leg(ax3, q_i, root, L1, L2, L3, colors_leg(i,:));
    end
    xlim(ax3,[-0.3,0.4]); ylim(ax3,[-0.35,0.35]); zlim(ax3,[-0.25,0.25]);
    title(ax3, sprintf('Body Yaw = %.1f°', rad2deg(yaw)),'Color','w','FontSize',12);
    drawnow; pause(0.05);
end

fprintf('  Visualization complete.\n');
end % ─────────────────────────────────────────────────────

%% ── Helper: draw single leg ──────────────────────────────
function draw_leg(ax, q, root, L1, L2, L3, c)
th1=q(1); th2=q(2); th3=q(3);
p0 = root;
p1 = root + [L1*cos(th1); L1*sin(th1); 0];
p2 = p1   + [L2*cos(th1)*cos(th2); L2*sin(th1)*cos(th2); -L2*sin(th2)];
p3 = p2   + [L3*cos(th1)*cos(th2+th3); L3*sin(th1)*cos(th2+th3); -L3*sin(th2+th3)];

pts = [p0,p1,p2,p3];
plot3(ax, pts(1,:), pts(2,:), pts(3,:), '-o', ...
      'Color', c, 'LineWidth', 2, 'MarkerSize', 4, ...
      'MarkerFaceColor', c);
end

function pos = leg_FK_pos(q, L1, L2, L3)
th1=q(1); th2=q(2); th3=q(3);
pos = [L1*cos(th1)+L2*cos(th1)*cos(th2)+L3*cos(th1)*cos(th2+th3);
       L1*sin(th1)+L2*sin(th1)*cos(th2)+L3*sin(th1)*cos(th2+th3);
                  -L2*sin(th2)          -L3*sin(th2+th3)];
end