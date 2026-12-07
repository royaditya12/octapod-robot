% ═══════════════════════════════════════════════════════════════════════
%  OCTAPOD GUI — Interactive Joint & SE(3) Configuration Viewer
%
%  Provides a real-time 3D viewer for the 30-DOF octapod spider robot.
%  The user can manipulate:
%    • SE(3) base pose  — 6 sliders for [X Y Z Roll Pitch Yaw]
%    • R^24 joint space — 24 sliders (8 legs × 3 joints: coxa, femur, tibia)
%
%  Configuration Space:  C = SE(3) × R^24   (30 dimensions total)
%    SE(3) = base position + orientation in world frame
%    R^24  = 24 bounded revolute joints
%
%  Architecture:
%    UI layout     → create_octapodGUI_UI.m   (sliders, panels, labels)
%    Robot builder → octapod_utils.m          (shared 30-DOF rigid body tree)
%    Rendering     → octapod_rendering.m      (ground plane, axes styling)
%    Core logic    → THIS FILE                (callbacks, SE(3) transform, render)
%
%  Requires: Robotics System Toolbox, octapod_utils.m,
%            octapod_rendering.m, create_octapodGUI_UI.m
% ═══════════════════════════════════════════════════════════════════════

function octapodGUI()

    % Add frontend folder to path (UI builders + rendering helpers)
    addpath(fullfile(fileparts(mfilename('fullpath')), 'frontend'));

    %% ═══════════════════════════════════════════════════════
    %  INITIALIZATION — build robot from shared utility
    %% ═══════════════════════════════════════════════════════
    utils  = octapod_utils();
    render = octapod_rendering();
    robot  = utils.buildOctapodRobot();   % 30-DOF rigid body tree
    q      = homeConfiguration(robot);    % default joint angles (24×1 column)

    % Identify movable (revolute) joints — used for slider indexing
    movIdx = find(~cellfun(@(b) strcmp(b.Joint.Type,'fixed'), robot.Bodies));
    numQ   = numel(movIdx);

    % SE(3) base pose: [X Y Z Roll Pitch Yaw] — starts at origin
    se3 = [0 0 0  0 0 0];

    % Slider configuration: {label, min, max, format, unit}
    se3Cfg = {'X',     -0.50,  0.50, '%.3f', 'm' ;
              'Y',     -0.50,  0.50, '%.3f', 'm' ;
              'Z',     -0.20,  0.30, '%.3f', 'm' ;
              'Roll',  -30,    30,   '%+.1f','°' ;
              'Pitch', -30,    30,   '%+.1f','°' ;
              'Yaw',   -180,   180,  '%+.1f','°' };

    % Joint angle limits (degrees) — editable per leg
    % Each row = one leg: [coxa_min coxa_max  femur_min femur_max  tibia_min tibia_max]
    %                       ────────────────  ─────────────────────  ──────────────────
    jointCfg = [ -45   45    -30   90     0  150 ;   % Leg 1 (front-right)
                 -45   45    -30   90     0  150 ;   % Leg 2 (front-left)
                 -45   45    -30   90     0  150 ;   % Leg 3 (mid-right)
                 -45   45    -30   90     0  150 ;   % Leg 4 (mid-left)
                 -45   45    -30   90     0  150 ;   % Leg 5 (rear-mid-right)
                 -45   45    -30   90     0  150 ;   % Leg 6 (rear-mid-left)
                 -45   45    -30   90     0  150 ;   % Leg 7 (rear-right)
                 -45   45    -30   90     0  150 ];  % Leg 8 (rear-left)

    %% ═══════════════════════════════════════════════════════
    %  BUILD UI — delegate all layout to the UI factory
    %% ═══════════════════════════════════════════════════════
    callbacks = struct('se3CB', @se3CB, 'sliderCB', @sliderCB);
    ui = create_octapodGUI_UI(callbacks, se3Cfg, movIdx, q, numQ, jointCfg);

    % Unpack handles used by main logic
    axR     = ui.axR;
    se3VH   = ui.se3VH;
    valTextH = ui.valTextH;

    % Initial full-scene render
    renderView();

    %% ═══════════════════════════════════════════════════════
    %  RENDER — clears axes and redraws the robot with current
    %           joint angles (q) and SE(3) base pose (se3).
    %           The robot is rendered at the origin, then an
    %           hgtransform applies the SE(3) translation + rotation.
    %% ═══════════════════════════════════════════════════════
    function renderView()
        cla(axR);

        % Show robot mesh at origin with current joint angles
        show(robot, q, 'Parent', axR, 'PreservePlot', false, 'Visuals', 'on', 'Frames', 'off');

        % Apply SE(3) base pose via hgtransform (translation + ZYX Euler rotation)
        T  = trvec2tform(se3(1:3)) * eul2tform(deg2rad(se3(4:6)), 'ZYX');
        hg = hgtransform('Parent', axR, 'Matrix', T);
        kids = axR.Children;
        set(kids(kids ~= hg), 'Parent', hg);

        % Ground plane + world axes + axes styling (from shared module)
        render.drawGroundPlane(axR, 0.75, -0.32, 0.1);
        render.drawWorldAxes(axR, -0.32, 0.08);
        render.setupAxesStyling(axR, [-0.80 0.80], [-0.80 0.80], [-0.55 0.60], 145, 25);
    end

    %% ═══════════════════════════════════════════════════════
    %  CALLBACKS — joint slider & SE(3) slider updates
    %% ═══════════════════════════════════════════════════════
    function sliderCB(src,~)
        % Joint slider changed — update joint angle and re-render
        j = str2double(src.Tag);
        q(j) = deg2rad(src.Value);
        valTextH(j).String = sprintf('%+.1f°', src.Value);
        renderView();
    end

    function se3CB(src,~)
        % SE(3) slider changed — update base pose component and re-render
        i = str2double(src.Tag);
        se3(i) = src.Value;
        se3VH(i).String = sprintf([se3Cfg{i,4} se3Cfg{i,5}], src.Value);
        renderView();
    end
end