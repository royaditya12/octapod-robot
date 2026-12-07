% ═══════════════════════════════════════════════════════════════════════
%  OCTAPOD C-SPACE SAMPLER — Halton-Sequence Configuration Space Explorer
%
%  Generates low-discrepancy sample points in the octapod's full
%  30-dimensional configuration space using a Halton sequence.
%
%  C-space = SE(3) × R^24   (30 dimensions total)
%    SE(3)  = [X Y Z Roll Pitch Yaw]  — base pose in world frame
%    R^24   = 24 revolute joint angles (8 legs × 3 joints)
%
%  Features:
%    • Generates N quasi-random Halton samples across all 30 dimensions
%    • Displays samples in a scrollable table
%    • Animates the robot visiting the first 10 sample points
%    • Shows configuration details (SE(3) + mean joint angle per leg)
%    • Toggle 3D sample cloud visualization
%
%  Architecture:
%    UI layout     → create_octapodSampler_UI.m  (buttons, panels, table)
%    Robot builder → octapod_utils.m             (shared 30-DOF rigid body tree)
%    Rendering     → octapod_rendering.m         (ground plane, axes styling)
%    Core logic    → THIS FILE                   (sampling, animation, display)
%
%  Requires: Robotics System Toolbox, octapod_utils.m,
%            octapod_rendering.m, create_octapodSampler_UI.m
% ═══════════════════════════════════════════════════════════════════════

function octapodSampler()

    % Add frontend folder to path (UI builders + rendering helpers)
    addpath(fullfile(fileparts(mfilename('fullpath')), 'frontend'));

    %% ═══════════════════════════════════════════════════════
    %  INITIALIZATION — build robot, compute joint limits
    %% ═══════════════════════════════════════════════════════
    utils  = octapod_utils();
    render = octapod_rendering();
    robot  = utils.buildOctapodRobot();   % 30-DOF rigid body tree
    q0     = homeConfiguration(robot);    % home joint angles (24×1)

    % Identify movable joints and extract their position limits (in degrees)
    movIdx = find(~cellfun(@(b) strcmp(b.Joint.Type,'fixed'), robot.Bodies));
    jLim = cell2mat(arrayfun(@(i) rad2deg(robot.Bodies{i}.Joint.PositionLimits), ...
        movIdx, 'UniformOutput', false)');

    % Full 30-D bounds: [SE(3) bounds ; joint angle bounds]
    allLo = [-0.50; -0.50; -0.20; -30; -30; -180; jLim(:,1)];
    allHi = [ 0.50;  0.50;  0.30;  30;  30;  180; jLim(:,2)];

    %% ═══════════════════════════════════════════════════════
    %  MUTABLE STATE — shared across callbacks
    %% ═══════════════════════════════════════════════════════
    samples   = [];       % Nx30 matrix of generated Halton samples
    lastCfg   = [];       % last rendered configuration (for refresh)
    showPts   = false;    % whether to show 3D sample cloud
    stopFlag  = false;    % animation stop flag
    isFullscr = false;    % fullscreen toggle state

    % Animation state — tracks current waypoint for overlay rendering
    animPts  = [];        % 10×3 XYZ positions of animated samples
    animPt   = 0;         % current waypoint index during animation
    animFrac = 0;         % interpolation fraction within current segment

    %% ═══════════════════════════════════════════════════════
    %  THEME COLORS
    %% ═══════════════════════════════════════════════════════
    ORG  = [0.94 0.46 0.06];
    GRN  = [0.06 0.68 0.34];
    RED  = [0.84 0.14 0.18];
    TEAL = [0.00 0.58 0.62];
    DTEAL = [0.00 0.38 0.42];

    %% ═══════════════════════════════════════════════════════
    %  BUILD UI — delegate all layout to the UI factory
    %% ═══════════════════════════════════════════════════════
    callbacks = struct( ...
        'toggleFullscreen', @toggleFullscreen, ...
        'generateCB',       @generateCB, ...
        'toggleShowPts',    @toggleShowPts, ...
        'animateCB',        @animateCB, ...
        'doStop',           @(~,~) doStop(), ...
        'closeFig',         @(~,~) closeFig());

    ui = create_octapodSampler_UI(callbacks);

    % Unpack handles used by main logic
    fig       = ui.fig;         axR       = ui.axR;
    tblPnl    = ui.tblPnl;      pnl       = ui.pnl;
    tbl       = ui.tbl;          nEdit     = ui.nEdit;
    statusTxt = ui.statusTxt;    showPtsBtn = ui.showPtsBtn;
    speedSld  = ui.speedSld;     animBtn   = ui.animBtn;
    sBtn      = ui.sBtn;         ptTxt     = ui.ptTxt;
    progFG    = ui.progFG;       cfgH      = ui.cfgH;
    legMeanH  = ui.legMeanH;     fsBtn     = ui.fsBtn;
    axR_pos   = ui.axR_pos;      tblPnl_pos = ui.tblPnl_pos;

    % Render initial pose — home configuration at origin
    renderAt([0 0 0 0 0 0, rad2deg(q0')]);

    %% ═══════════════════════════════════════════════════════
    %  GENERATE CALLBACK — create N Halton samples
    %  The Halton sequence provides low-discrepancy quasi-random
    %  points that cover the C-space more uniformly than pseudo-random.
    %% ═══════════════════════════════════════════════════════
    function generateCB(~,~)
        N = round(str2double(nEdit.String));
        if isnan(N) || N < 1 || N > 50000
            statusTxt.String = '⚠  Enter N between 1 and 50 000';
            statusTxt.ForegroundColor = RED; return;
        end
        statusTxt.String = sprintf('Generating %d Halton points …', N);
        statusTxt.ForegroundColor = ORG; drawnow;

        % Generate Halton sequence and scale to C-space bounds
        H = haltonSeq(N, 30);
        samples = allLo' + H .* (allHi - allLo)';

        % Select 10 random samples for animation
        nAnim = min(10, N);
        samples(1:nAnim,:) = samples(sort(randperm(N, nAnim)),:);
        animPts = samples(1:nAnim, 1:3);
        animPt = 0;  animFrac = 0;

        % Populate results table
        tbl.Data = [num2cell((1:N)'), num2cell(round(samples, 3))];

        % Enable animation buttons
        animBtn.Enable = 'on';  sBtn.Enable = 'on';  showPtsBtn.Enable = 'on';
        ptTxt.String = sprintf('0 / %d', nAnim);
        progFG.Position(3) = 0.001;
        statusTxt.String = sprintf('✓  %d points generated  ·  Animate first %d  →', N, nAnim);
        statusTxt.ForegroundColor = GRN;
        if ~isempty(lastCfg), renderAt(lastCfg); end
    end

    %% ═══════════════════════════════════════════════════════
    %  SAMPLE CLOUD TOGGLE — show/hide 3D point cloud
    %% ═══════════════════════════════════════════════════════
    function toggleShowPts(~,~)
        showPts = ~showPts;
        if showPts
            showPtsBtn.String = '◉  Show Sample Points  [ ON ]';
            showPtsBtn.BackgroundColor = TEAL;
        else
            showPtsBtn.String = '◉  Show Sample Points  [ OFF ]';
            showPtsBtn.BackgroundColor = DTEAL;
        end
        if ~isempty(lastCfg), renderAt(lastCfg); end
    end

    %% ═══════════════════════════════════════════════════════
    %  ANIMATE — walk through 10 sample configurations
    %  Smoothly interpolates between consecutive samples
    %  with configurable transition speed.
    %% ═══════════════════════════════════════════════════════
    function animateCB(~,~)
        if isempty(samples), return; end
        stopFlag = false;  animBtn.Enable = 'off';
        nAnim  = min(10, size(samples,1));
        nFrames = max(3, round(speedSld.Value));

        for pt = 1:nAnim
            if stopFlag, break; end
            cfg = samples(pt,:);
            ptTxt.String = sprintf('Point  %d / %d', pt, nAnim);
            progFG.Position(3) = max(0.001, (pt-1)/nAnim);
            statusTxt.String = sprintf('▶  Waypoint %d of %d', pt, nAnim);
            statusTxt.ForegroundColor = GRN;

            if pt == 1
                % Jump directly to first point
                animPt = 1;  animFrac = 1;
                renderAt(cfg);  updateCfgDisplay(cfg);  pause(0.30);
            else
                % Interpolate from previous to current sample
                prev = samples(pt-1,:);
                for f = 1:nFrames
                    if stopFlag, break; end
                    t = f / nFrames;
                    animPt = pt;  animFrac = t;
                    renderAt(prev + t*(cfg - prev));
                    updateCfgDisplay(prev + t*(cfg - prev));
                end
            end

            if ~stopFlag
                animPt = pt;  animFrac = 1;
                renderAt(cfg);  updateCfgDisplay(cfg);
                progFG.Position(3) = max(0.001, pt/nAnim);
                pause(0.25);
            end
        end

        animBtn.Enable = 'on';
        if ~stopFlag
            ptTxt.String = sprintf('✓  Done — %d waypoints visited', nAnim);
            statusTxt.String = '✓  Animation complete';
            statusTxt.ForegroundColor = GRN;
            progFG.Position(3) = 1.0;
        end
    end

    function doStop()
        stopFlag = true;  animBtn.Enable = 'on';
        statusTxt.String = '■  Stopped';
        statusTxt.ForegroundColor = RED;
    end

    %% ═══════════════════════════════════════════════════════
    %  RENDER — shows robot at a given 30-D configuration
    %  cfg = [x y z Roll Pitch Yaw j1 j2 ... j24] (all in degrees)
    %
    %  The robot is rendered at origin, then an hgtransform
    %  applies the SE(3) base pose. Ground plane and styling
    %  are drawn using the shared rendering module.
    %% ═══════════════════════════════════════════════════════
    function renderAt(cfg)
        lastCfg = cfg;
        cla(axR);

        % Show robot with joint angles (converted to radians)
        show(robot, deg2rad(cfg(7:30)'), 'Parent', axR, ...
            'PreservePlot', false, 'Visuals', 'on', 'Frames', 'off');

        % Apply SE(3) base pose via hgtransform
        hg = hgtransform('Parent', axR, 'Matrix', ...
            trvec2tform(cfg(1:3)) * eul2tform(deg2rad(cfg(4:6)), 'ZYX'));
        ch = get(axR, 'Children');
        set(ch(ch ~= hg), 'Parent', hg);

        % Ground plane + styling (shared module)
        render.drawGroundPlane(axR, 0.75, -0.33, 0.1);
        render.setupAxesStyling(axR, [-0.62 0.62], [-0.62 0.62], [-0.42 0.52], 145, 25);

        % World-frame axis arrows + labels
        axClr = [0.88 0.14 0.14; 0.10 0.68 0.22; 0.12 0.36 0.88];
        axDir = [0.14 0 0; 0 0.14 0; 0 0 0.14];
        axLbl = {'X','Y','Z'};
        gz = -0.33;
        axPos = [0.16 0 gz+0.012; 0 0.16 gz+0.012; 0 0 gz+0.155];
        for a = 1:3
            quiver3(axR, 0, 0, gz+0.012, axDir(a,1), axDir(a,2), axDir(a,3), ...
                'Color', axClr(a,:), 'LineWidth', 2.5, 'MaxHeadSize', 0.4, 'AutoScale', 'off');
            text(axR, axPos(a,1), axPos(a,2), axPos(a,3), axLbl{a}, ...
                'Color', axClr(a,:), 'FontSize', 8, 'FontWeight', 'bold');
        end

        % Optional: 3D sample cloud overlay
        if showPts && ~isempty(samples)
            drawSampleCloud();
        end

        % Animation waypoint overlay
        drawWaypointOverlay(gz);
        rotate3d(axR, 'on');
        drawnow;
    end

    %% ═══════════════════════════════════════════════════════
    %  SAMPLE CLOUD — scatter plot of XYZ positions
    %% ═══════════════════════════════════════════════════════
    function drawSampleCloud()
        N = size(samples, 1);
        scatter3(axR, samples(:,1), samples(:,2), samples(:,3), 18, ...
            repmat([0.00 0.72 0.78], N, 1), ...
            'filled', 'MarkerFaceAlpha', 0.55, 'MarkerEdgeAlpha', 0);
        text(axR, 0.60, -0.58, -0.38, sprintf('N = %d pts', N), ...
            'FontSize', 7.5, 'Color', [0.00 0.50 0.56], ...
            'FontWeight', 'bold', 'HorizontalAlignment', 'right');
    end

    %% ═══════════════════════════════════════════════════════
    %  WAYPOINT OVERLAY — draws the animation path on the 3D scene
    %  Shows: ghost path, visited segments, active/future markers,
    %         interpolation diamond for in-progress transitions.
    %% ═══════════════════════════════════════════════════════
    function drawWaypointOverlay(gz)
        if isempty(animPts), return; end
        px = animPts(:,1);  py = animPts(:,2);  pz = animPts(:,3);
        nW = size(animPts, 1);

        % Ghost dashed path
        plot3(axR, px, py, pz, '--', 'Color', [0.56 0.28 0.82 0.65], 'LineWidth', 1.4);

        % Solid visited path segments
        if animPt >= 2
            plot3(axR, px(1:min(animPt,nW)), py(1:min(animPt,nW)), pz(1:min(animPt,nW)), ...
                '-', 'Color', [0.06 0.68 0.34 0.95], 'LineWidth', 2.8);
        end

        % Waypoint markers — color-coded by visit status
        CLR = [0.58 0.64 0.80; 0.06 0.68 0.34; 0.94 0.56 0.04];  % future, visited, active
        for w = 1:nW
            if animPt == 0 || w > animPt,  ci = 1; msz = 9;   % future
            elseif w < animPt,             ci = 2; msz = 10;  % visited
            else,                          ci = 3; msz = 15;  % active
            end
            clr = CLR(ci,:);
            % Vertical drop line to ground
            plot3(axR, [px(w) px(w)], [py(w) py(w)], [pz(w) gz], ':', 'Color', [clr 0.35], 'LineWidth', 0.9);
            % Marker dot
            plot3(axR, px(w), py(w), pz(w), 'o', 'MarkerSize', msz, ...
                'MarkerFaceColor', clr, 'MarkerEdgeColor', [0.25 0.28 0.38], 'LineWidth', 1.2);
            % Label
            text(axR, px(w)+0.035, py(w)+0.025, pz(w)+0.045, sprintf('P%d', w), ...
                'Color', [0.12 0.16 0.36], 'FontSize', 8, 'FontWeight', 'bold');
        end

        % Interpolation diamond — shows exact position mid-transition
        if animPt >= 2 && animFrac < 1
            ip = animPts(animPt-1,:) + animFrac*(animPts(animPt,:) - animPts(animPt-1,:));
            plot3(axR, ip(1), ip(2), ip(3), 'd', 'MarkerSize', 12, ...
                'MarkerFaceColor', [0.92 0.22 0.28], ...
                'MarkerEdgeColor', [0.20 0.22 0.32], 'LineWidth', 1.4);
        end
    end

    %% ═══════════════════════════════════════════════════════
    %  CONFIGURATION DISPLAY — update SE(3) and joint summary
    %% ═══════════════════════════════════════════════════════
    function updateCfgDisplay(cfg)
        fmts = {'%.3f','%.3f','%.3f','%+.1f','%+.1f','%+.1f'};
        for i = 1:6, cfgH(i).String = sprintf(fmts{i}, cfg(i)); end
        for lg = 1:8
            legMeanH(lg).String = sprintf('%+.0f°', mean(cfg(6+(lg-1)*3+(1:3))));
        end
    end

    %% ═══════════════════════════════════════════════════════
    %  FULLSCREEN TOGGLE — expand/collapse 3D viewport
    %% ═══════════════════════════════════════════════════════
    function toggleFullscreen(~,~)
        isFullscr = ~isFullscr;
        if isFullscr
            axR.Position = [0.002 0.002 0.996 0.952];
            tblPnl.Visible = 'off';  pnl.Visible = 'off';
            fsBtn.String = '⊠  Exit Fullscreen';
            fsBtn.BackgroundColor = RED;
            fsBtn.Position = [0.002 0.958 0.200 0.030];
        else
            axR.Position = axR_pos;
            tblPnl.Visible = 'on';  pnl.Visible = 'on';
            fsBtn.String = '⛶  Fullscreen';
            fsBtn.BackgroundColor = [0.22 0.55 0.95];
            fsBtn.Position = [0.895 0.958 0.098 0.030];
        end
        rotate3d(axR, 'on');
    end

    function closeFig(), stopFlag = true; pause(0.05); delete(fig); end
end

%% ═══════════════════════════════════════════════════════════════════════
%  HALTON SEQUENCE GENERATOR
%  Generates an n × d matrix of quasi-random Halton sequence values in [0,1].
%  Uses the first d primes as bases for each dimension.
%  Low-discrepancy sequences spread samples more uniformly than
%  pseudo-random number generators, improving coverage of high-D spaces.
%% ═══════════════════════════════════════════════════════════════════════
function H = haltonSeq(n, d)
    P = [2 3 5 7 11 13 17 19 23 29 31 37 41 43 47 53 59 61 67 71 ...
         73 79 83 89 97 101 103 107 109 113];
    H = zeros(n, d);
    for j = 1:d
        b = P(j);
        for i = 1:n
            f = 1;  r = 0;  k = i;
            while k > 0
                f = f / b;
                r = r + f * mod(k, b);
                k = floor(k / b);
            end
            H(i,j) = r;
        end
    end
end