% ═══════════════════════════════════════════════════════════════════════
%  OCTAPOD_RENDERING — Shared 3D visualization helpers
%
%  Provides reusable rendering primitives used by:
%    • octapod_PathPlanner_RRTstar.m  (scene, obstacles, ghosts)
%    • octapodSampler.m              (ground plane, axes styling)
%    • octapodGUI.m                  (ground plane, axes styling)
%
%  All functions are returned as a struct of function handles so that
%  callers can invoke them as:  render = octapod_rendering();
%                                render.drawGroundPlane(ax, ...);
%
%  Requires: MATLAB Robotics System Toolbox (for trvec2tform/eul2tform)
% ═══════════════════════════════════════════════════════════════════════

function render = octapod_rendering()
    render.drawGroundPlane   = @drawGroundPlane;
    render.setupAxesStyling  = @setupAxesStyling;
    render.drawWorldAxes     = @drawWorldAxes;
    render.drawObstacle      = @drawObstacle;
    render.drawGhost         = @drawGhost;
    render.renderPathPlanner = @renderPathPlanner;
end

%% ═══════════════════════════════════════════════════════════════════════
%  GROUND PLANE — semi-transparent checkerboard grid
%  Parameters:
%    ax    — target axes handle
%    gSize — half-extent of the grid (default 0.75)
%    gz    — Z height of the ground plane (default -0.33)
%    step  — grid line spacing (default 0.10)
% ═══════════════════════════════════════════════════════════════════════
function drawGroundPlane(ax, gSize, gz, step)
    if nargin < 2 || isempty(gSize), gSize = 0.75; end
    if nargin < 3 || isempty(gz),    gz = -0.33;   end
    if nargin < 4 || isempty(step),  step = 0.10;   end

    % Translucent ground patch
    patch(ax, gSize*[-1 1 1 -1], gSize*[-1 -1 1 1], [gz gz gz gz], ...
        'FaceColor', [0.88 0.90 0.88], 'FaceAlpha', 0.25, 'EdgeColor', 'none');

    % Grid lines
    gc = [0.65 0.67 0.63 0.25];
    for g = -gSize:step:gSize
        plot3(ax, [g g], [-gSize gSize], [gz gz] - 0.001, 'Color', gc, 'LineWidth', 0.5);
        plot3(ax, [-gSize gSize], [g g], [gz gz] - 0.001, 'Color', gc, 'LineWidth', 0.5);
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  AXES STYLING — consistent light theme across all octapod viewers
%  Parameters:
%    ax          — target axes handle
%    xlims/ylims/zlims — axis limits [lo hi]
%    viewAz/viewEl     — camera azimuth and elevation
% ═══════════════════════════════════════════════════════════════════════
function setupAxesStyling(ax, xlims, ylims, zlims, viewAz, viewEl)
    set(ax, 'Color', [0.95 0.96 0.98], ...
        'GridColor', [0.70 0.72 0.75], ...
        'XColor', [0.30 0.30 0.35], ...
        'YColor', [0.30 0.30 0.35], ...
        'ZColor', [0.30 0.30 0.35]);
    grid(ax, 'on');
    axis(ax, 'equal');
    set(ax, 'XLim', xlims, 'YLim', ylims, 'ZLim', zlims);
    view(ax, viewAz, viewEl);
    xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
    camlight(ax, 'headlight'); camlight(ax, 'left');
    lighting(ax, 'gouraud');
end

%% ═══════════════════════════════════════════════════════════════════════
%  WORLD AXES — RGB arrows at the origin (X=red, Y=green, Z=blue)
%  Parameters:
%    ax     — target axes handle
%    gz     — Z position of origin (ground level)
%    len    — arrow length (default 0.12)
% ═══════════════════════════════════════════════════════════════════════
function drawWorldAxes(ax, gz, len)
    if nargin < 3, len = 0.12; end
    quiver3(ax, 0, 0, gz+0.01, len, 0,   0,   'Color', [0.85 0.15 0.15], 'LineWidth', 2, 'MaxHeadSize', 0.4, 'AutoScale', 'off');
    quiver3(ax, 0, 0, gz+0.01, 0,   len, 0,   'Color', [0.15 0.70 0.20], 'LineWidth', 2, 'MaxHeadSize', 0.4, 'AutoScale', 'off');
    quiver3(ax, 0, 0, gz+0.01, 0,   0,   len, 'Color', [0.15 0.40 0.90], 'LineWidth', 2, 'MaxHeadSize', 0.4, 'AutoScale', 'off');
end

%% ═══════════════════════════════════════════════════════════════════════
%  DRAW OBSTACLE — renders a box, sphere, or cylinder obstacle
%  Parameters:
%    ax  — target axes handle
%    obs — obstacle struct with fields: .type, .center, .params
% ═══════════════════════════════════════════════════════════════════════
function drawObstacle(ax, obs)
    OBS_COLOR = [0.90 0.25 0.18];
    OBS_EDGE  = [0.60 0.15 0.10];

    switch obs.type
        case 'box'
            c = obs.center;  d = obs.params / 2;
            V = [c(1)-d(1) c(2)-d(2) c(3)-d(3); c(1)+d(1) c(2)-d(2) c(3)-d(3);
                 c(1)+d(1) c(2)+d(2) c(3)-d(3); c(1)-d(1) c(2)+d(2) c(3)-d(3);
                 c(1)-d(1) c(2)-d(2) c(3)+d(3); c(1)+d(1) c(2)-d(2) c(3)+d(3);
                 c(1)+d(1) c(2)+d(2) c(3)+d(3); c(1)-d(1) c(2)+d(2) c(3)+d(3)];
            F = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 1 2 3 4; 5 6 7 8];
            patch(ax, 'Vertices', V, 'Faces', F, ...
                'FaceColor', OBS_COLOR, 'FaceAlpha', 0.45, ...
                'EdgeColor', OBS_EDGE, 'LineWidth', 1.2);

        case 'sphere'
            [X, Y, Z] = sphere(20);
            surf(ax, obs.center(1)+obs.params*X, obs.center(2)+obs.params*Y, obs.center(3)+obs.params*Z, ...
                'FaceColor', OBS_COLOR, 'FaceAlpha', 0.40, ...
                'EdgeColor', OBS_EDGE, 'EdgeAlpha', 0.15);

        case 'cylinder'
            [X, Y, Z] = cylinder(obs.params(1), 24);
            Z = Z * obs.params(2) - obs.params(2)/2;
            surf(ax, obs.center(1)+X, obs.center(2)+Y, obs.center(3)+Z, ...
                'FaceColor', OBS_COLOR, 'FaceAlpha', 0.40, ...
                'EdgeColor', OBS_EDGE, 'EdgeAlpha', 0.15);
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  DRAW GHOST — start/goal configuration marker with collision overlay
%  Parameters:
%    ax          — target axes handle
%    cfg         — 1×6 SE(3) config [x y z Yaw Pitch Roll]
%    clr         — RGB color for the marker
%    label       — text label ('START' or 'GOAL')
%    spheresBase — Nx4 body bounding spheres [cx cy cz r] (optional)
%    isColliding — boolean, true to draw red collision spheres (optional)
% ═══════════════════════════════════════════════════════════════════════
function drawGhost(ax, cfg, clr, label, spheresBase, isColliding)
    % Central marker dot
    plot3(ax, cfg(1), cfg(2), cfg(3), 'o', ...
        'MarkerSize', 16, 'MarkerFaceColor', clr, ...
        'MarkerEdgeColor', clr*0.6, 'LineWidth', 2);

    % Label above marker
    text(ax, cfg(1), cfg(2), cfg(3)+0.07, label, ...
        'Color', clr, 'FontSize', 9, 'FontWeight', 'bold', ...
        'HorizontalAlignment', 'center');

    % Footprint ring — radius estimated from body spheres
    if nargin >= 5 && ~isempty(spheresBase)
        linkDists = sqrt(sum(spheresBase(:,1:3).^2, 2)) + spheresBase(:,4);
        r = min(max(linkDists), 0.25);   % clamp to 25 cm visual max
    else
        r = 0.12;
    end
    th = linspace(0, 2*pi, 40);
    plot3(ax, cfg(1)+r*cos(th), cfg(2)+r*sin(th), repmat(cfg(3),1,40), ...
        '-', 'Color', [clr 0.4], 'LineWidth', 1.5);

    % If colliding, draw translucent red collision spheres
    if nargin >= 6 && isColliding
        T = trvec2tform(cfg(1:3)) * eul2tform(deg2rad(cfg(4:6)), 'ZYX');
        R = T(1:3,1:3);  t_vec = T(1:3,4);
        centers = (R * spheresBase(:,1:3)' + t_vec)';
        [X, Y, Z] = sphere(8);
        for s = 1:size(centers,1)
            surf(ax, centers(s,1)+spheresBase(s,4)*X, ...
                     centers(s,2)+spheresBase(s,4)*Y, ...
                     centers(s,3)+spheresBase(s,4)*Z, ...
                'FaceColor', 'r', 'FaceAlpha', 0.15, 'EdgeColor', 'none');
        end
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  RENDER PATH PLANNER SCENE — full 3D scene for the RRT* planner
%  Draws: ground plane, world axes, obstacles, start/goal ghosts, path
%  Parameters:
%    ax          — target axes handle
%    obstacles   — struct array of obstacles
%    startCfg    — 1×6 start SE(3) config
%    goalCfg     — 1×6 goal SE(3) config
%    rrtPath     — Nx6 planned path (can be empty)
%    utils       — octapod_utils struct
%    robot       — rigidBodyTree
%    q_home      — home joint configuration
%    colors      — struct with fields: GRN, RED, GOLD
% ═══════════════════════════════════════════════════════════════════════
function renderPathPlanner(ax, obstacles, startCfg, goalCfg, rrtPath, utils, robot, q_home, colors)
    cla(ax);

    % Ground plane and world-frame axes
    gS = 1.2;  gz = -0.33;
    drawGroundPlane(ax, gS, gz, 0.1);
    drawWorldAxes(ax, gz, 0.12);

    % Obstacles
    for oi = 1:numel(obstacles)
        drawObstacle(ax, obstacles(oi));
    end

    % Compute swept bounding spheres for collision visualization
    sBase = [];
    for ph = 0:0.25:0.75
        q_g = utils.generateGaitAngles(ph, q_home);
        sph = utils.getBodySpheres(robot, q_g);
        sBase = [sBase; sph(2:end,:)]; %#ok<AGROW>
    end
    sBase = [sph(1,:); sBase];   % add chassis sphere once

    % Check start/goal collision for ghost rendering
    sCol = utils.fastCollision(startCfg, sBase, obstacles);
    gCol = utils.fastCollision(goalCfg,  sBase, obstacles);

    % Start & Goal ghosts
    drawGhost(ax, startCfg, colors.GRN, 'START', sBase, sCol);
    drawGhost(ax, goalCfg,  colors.RED, 'GOAL',  sBase, gCol);

    % Optimal path overlay
    if ~isempty(rrtPath)
        plot3(ax, rrtPath(:,1), rrtPath(:,2), rrtPath(:,3), ...
            '-', 'Color', colors.GOLD, 'LineWidth', 3);
    end

    % Axes styling — white/light theme
    setupAxesStyling(ax, [-0.50 1.20], [-0.70 0.70], [-0.40 0.50], 150, 28);
    title(ax, 'RRT* Optimal Path Planning', 'Color', [0.10 0.20 0.50], 'FontSize', 13);
    rotate3d(ax, 'on');
end
