% ═══════════════════════════════════════════════════════════════════════
%  OCTAPOD PATH PLANNER — RRT (Rapidly-exploring Random Tree)
%
%  Interactive GUI for:
%    • Adding/removing 3D obstacles (box, sphere, cylinder)
%    • Setting start & goal SE(3) configurations
%    • Tuning RRT parameters (step size, max iterations, goal bias)
%    • REAL-TIME visualization of tree growth during planning
%    • Smooth robot walking animation along the found path
%
%  Configuration space: SE(3) for base body (6D workspace planning)
%  Leg joints generated automatically via gait controller.
%
%  Requires: Robotics System Toolbox, octapod_utils.m
% ═══════════════════════════════════════════════════════════════════════

function octapod_PathPlanner_RRT()

    utils = octapod_utils();
    robot = utils.buildOctapodRobot();
    q_home = homeConfiguration(robot);

    %% ================= STATE =================
    obstacles = struct('type',{},'center',{},'params',{});
    startCfg = [0 0 0 0 0 0];         % [x y z roll pitch yaw]
    goalCfg  = [0.60 0 0 0 0 0];
    rrtNodes = [];  rrtEdges = [];  rrtPath = [];
    stopFlag = false;  isPlanning = false;  isAnimating = false;

    % RRT parameters
    stepSize   = 0.05;
    maxIter    = 2000;
    goalBias   = 0.15;
    goalTol    = 0.06;

    % Workspace bounds for planning
    ws_lo = [-0.30 -0.50 -0.10 -20 -15 -90];
    ws_hi = [ 1.00  0.50  0.20  20  15  90];

    %% ================= COLORS =================
    BG   = [0.06 0.07 0.12];    PANEL = [0.08 0.10 0.16];
    BG2  = [0.10 0.13 0.22];    BG3   = [0.12 0.15 0.25];
    ACC  = [0.20 0.55 1.00];    GRN   = [0.10 0.85 0.50];
    RED  = [0.95 0.20 0.25];    ORG   = [1.00 0.60 0.15];
    PUR  = [0.65 0.30 0.90];    TEAL  = [0.00 0.75 0.70];
    WHT  = [0.90 0.92 0.96];    DIM   = [0.40 0.45 0.58];
    GOLD = [1.00 0.82 0.20];    CYAN  = [0.30 0.85 0.95];

    %% ================= FIGURE =================
    fig = figure('Name','OCTAPOD · RRT Path Planner · SE(3)×R²⁴', ...
        'NumberTitle','off','Color',BG, ...
        'Position',[30 30 1680 920],'CloseRequestFcn',@closeFig, ...
        'MenuBar','none','ToolBar','none');

    %% ================= 3D VIEWPORT (right side) =================
    axR = axes('Parent',fig,'Units','normalized','Position',[0.275 0.01 0.72 0.98]);
    hold(axR,'on'); rotate3d(axR,'on');

    %% ================= LEFT PANEL =================
    pnl = uipanel(fig,'Title','','BorderType','none','BackgroundColor',PANEL, ...
        'Units','normalized','Position',[0 0 0.27 1]);

    % --- Header ---
    uicontrol(pnl,'Style','text','String','  ⬡ RRT PATH PLANNER', ...
        'Units','normalized','Position',[0 0.965 1 0.033], ...
        'FontSize',11,'FontWeight','bold','HorizontalAlign','left', ...
        'BackgroundColor',ACC,'ForegroundColor',WHT);
    uicontrol(pnl,'Style','text','String','  Rapidly-exploring Random Tree  ·  SE(3) Workspace', ...
        'Units','normalized','Position',[0 0.945 1 0.018], ...
        'FontSize',7,'FontWeight','bold','HorizontalAlign','left', ...
        'BackgroundColor',[0.10 0.15 0.30],'ForegroundColor',ACC);

    % ──────────── OBSTACLE EDITOR ────────────
    mkHdr(pnl,'  OBSTACLE EDITOR',0.920,[0.15 0.10 0.06],ORG);
    obsTypeStr = {'Box','Sphere','Cylinder'};
    uicontrol(pnl,'Style','text','String','Type:','Units','normalized', ...
        'Position',[0.03 0.890 0.14 0.022],'FontSize',8,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsTypePop = uicontrol(pnl,'Style','popupmenu','String',obsTypeStr, ...
        'Units','normalized','Position',[0.18 0.888 0.35 0.028],'FontSize',8);

    % Position
    uicontrol(pnl,'Style','text','String','Pos X','Units','normalized', ...
        'Position',[0.03 0.858 0.12 0.020],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsXEdit = uicontrol(pnl,'Style','edit','String','0.35','Units','normalized', ...
        'Position',[0.16 0.856 0.14 0.026],'FontSize',8);
    uicontrol(pnl,'Style','text','String','Y','Units','normalized', ...
        'Position',[0.32 0.858 0.06 0.020],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsYEdit = uicontrol(pnl,'Style','edit','String','0.00','Units','normalized', ...
        'Position',[0.39 0.856 0.14 0.026],'FontSize',8);
    uicontrol(pnl,'Style','text','String','Z','Units','normalized', ...
        'Position',[0.55 0.858 0.06 0.020],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsZEdit = uicontrol(pnl,'Style','edit','String','0.00','Units','normalized', ...
        'Position',[0.62 0.856 0.14 0.026],'FontSize',8);

    % Size
    uicontrol(pnl,'Style','text','String','Size / Radius','Units','normalized', ...
        'Position',[0.03 0.826 0.28 0.020],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsSxEdit = uicontrol(pnl,'Style','edit','String','0.10','Units','normalized', ...
        'Position',[0.03 0.800 0.14 0.026],'FontSize',8);
    obsSyEdit = uicontrol(pnl,'Style','edit','String','0.25','Units','normalized', ...
        'Position',[0.19 0.800 0.14 0.026],'FontSize',8);
    obsSzEdit = uicontrol(pnl,'Style','edit','String','0.30','Units','normalized', ...
        'Position',[0.35 0.800 0.14 0.026],'FontSize',8);
    uicontrol(pnl,'Style','text','String','sx   sy   sz (or r, r h)','Units','normalized', ...
        'Position',[0.52 0.802 0.45 0.020],'FontSize',6.5,'BackgroundColor',PANEL,'ForegroundColor',DIM);

    mkBtn(pnl,'+ Add Obstacle',[0.03 0.762 0.44 0.032],ORG,@addObstacleCB);
    mkBtn(pnl,'✕ Clear All',[0.50 0.762 0.46 0.032],RED,@clearObstaclesCB);

    % Obstacle list
    obsListBox = uicontrol(pnl,'Style','listbox','String',{}, ...
        'Units','normalized','Position',[0.03 0.690 0.70 0.064],'FontSize',7, ...
        'BackgroundColor',BG2,'ForegroundColor',WHT);
    mkBtn(pnl,'Del',[0.76 0.720 0.20 0.032],[0.60 0.15 0.15],@deleteObstacleCB);

    % ──────────── START / GOAL ────────────
    mkHdr(pnl,'  START & GOAL CONFIGURATION',0.660,[0.04 0.14 0.08],GRN);
    labels = {'X (m)','Y (m)','Z (m)','Roll °','Pitch °','Yaw °'};
    sLo = [-0.30 -0.50 -0.10 -30 -20 -180];
    sHi = [ 1.00  0.50  0.20  30  20  180];
    startSld = gobjects(6,1); goalSld = gobjects(6,1);
    startVal = gobjects(6,1); goalVal = gobjects(6,1);
    sH = 0.026;

    uicontrol(pnl,'Style','text','String','START','Units','normalized', ...
        'Position',[0.03 0.632 0.14 0.020],'FontSize',7.5,'FontWeight','bold', ...
        'BackgroundColor',PANEL,'ForegroundColor',GRN);
    uicontrol(pnl,'Style','text','String','GOAL','Units','normalized', ...
        'Position',[0.53 0.632 0.14 0.020],'FontSize',7.5,'FontWeight','bold', ...
        'BackgroundColor',PANEL,'ForegroundColor',RED);

    for i = 1:6
        yP = 0.630 - i*sH;
        uicontrol(pnl,'Style','text','String',labels{i},'Units','normalized', ...
            'Position',[0.03 yP+0.003 0.12 0.018],'FontSize',6,'BackgroundColor',PANEL,'ForegroundColor',DIM);
        startSld(i) = uicontrol(pnl,'Style','slider','Min',sLo(i),'Max',sHi(i),'Value',startCfg(i), ...
            'Units','normalized','Position',[0.16 yP+0.005 0.18 0.016], ...
            'Tag',sprintf('s%d',i),'Callback',@startSldCB,'BackgroundColor',GRN);
        startVal(i) = uicontrol(pnl,'Style','text','String',sprintf('%.2f',startCfg(i)), ...
            'Units','normalized','Position',[0.35 yP+0.001 0.12 0.020], ...
            'FontSize',6.5,'BackgroundColor',PANEL,'ForegroundColor',GRN);
        goalSld(i) = uicontrol(pnl,'Style','slider','Min',sLo(i),'Max',sHi(i),'Value',goalCfg(i), ...
            'Units','normalized','Position',[0.53 yP+0.005 0.18 0.016], ...
            'Tag',sprintf('g%d',i),'Callback',@goalSldCB,'BackgroundColor',RED);
        goalVal(i) = uicontrol(pnl,'Style','text','String',sprintf('%.2f',goalCfg(i)), ...
            'Units','normalized','Position',[0.72 yP+0.001 0.12 0.020], ...
            'FontSize',6.5,'BackgroundColor',PANEL,'ForegroundColor',RED);
    end

    % ──────────── RRT PARAMETERS ────────────
    yBase = 0.630 - 6*sH - 0.020;
    mkHdr(pnl,'  RRT PARAMETERS',yBase,[0.06 0.06 0.18],PUR);

    paramY = yBase - 0.030;
    uicontrol(pnl,'Style','text','String','Step Size','Units','normalized', ...
        'Position',[0.03 paramY 0.22 0.020],'FontSize',7.5,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    stepSld = uicontrol(pnl,'Style','slider','Min',0.01,'Max',0.15,'Value',stepSize, ...
        'Units','normalized','Position',[0.26 paramY+0.003 0.42 0.016],'BackgroundColor',PUR);
    stepTxt = uicontrol(pnl,'Style','text','String',sprintf('%.3f',stepSize), ...
        'Units','normalized','Position',[0.70 paramY 0.26 0.020], ...
        'FontSize',7.5,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',GOLD);
    set(stepSld,'Callback',@(s,~) updateParam(s,stepTxt,'%.3f','step'));

    paramY = paramY - 0.030;
    uicontrol(pnl,'Style','text','String','Max Iterations','Units','normalized', ...
        'Position',[0.03 paramY 0.22 0.020],'FontSize',7.5,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    iterSld = uicontrol(pnl,'Style','slider','Min',100,'Max',10000,'Value',maxIter, ...
        'Units','normalized','Position',[0.26 paramY+0.003 0.42 0.016],'BackgroundColor',PUR);
    iterTxt = uicontrol(pnl,'Style','text','String',sprintf('%d',maxIter), ...
        'Units','normalized','Position',[0.70 paramY 0.26 0.020], ...
        'FontSize',7.5,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',GOLD);
    set(iterSld,'Callback',@(s,~) updateParam(s,iterTxt,'%d','iter'));

    paramY = paramY - 0.030;
    uicontrol(pnl,'Style','text','String','Goal Bias (%)','Units','normalized', ...
        'Position',[0.03 paramY 0.22 0.020],'FontSize',7.5,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    biasSld = uicontrol(pnl,'Style','slider','Min',0,'Max',0.40,'Value',goalBias, ...
        'Units','normalized','Position',[0.26 paramY+0.003 0.42 0.016],'BackgroundColor',PUR);
    biasTxt = uicontrol(pnl,'Style','text','String',sprintf('%.0f%%',goalBias*100), ...
        'Units','normalized','Position',[0.70 paramY 0.26 0.020], ...
        'FontSize',7.5,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',GOLD);
    set(biasSld,'Callback',@(s,~) updateParam(s,biasTxt,'bias','bias'));

    paramY = paramY - 0.030;
    uicontrol(pnl,'Style','text','String','Goal Tolerance','Units','normalized', ...
        'Position',[0.03 paramY 0.22 0.020],'FontSize',7.5,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    tolSld = uicontrol(pnl,'Style','slider','Min',0.02,'Max',0.20,'Value',goalTol, ...
        'Units','normalized','Position',[0.26 paramY+0.003 0.42 0.016],'BackgroundColor',PUR);
    tolTxt = uicontrol(pnl,'Style','text','String',sprintf('%.3f',goalTol), ...
        'Units','normalized','Position',[0.70 paramY 0.26 0.020], ...
        'FontSize',7.5,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',GOLD);
    set(tolSld,'Callback',@(s,~) updateParam(s,tolTxt,'%.3f','tol'));

    % Tree viz toggle
    paramY = paramY - 0.028;
    showTreeChk = uicontrol(pnl,'Style','checkbox','String',' Show RRT tree growth', ...
        'Value',1,'Units','normalized','Position',[0.03 paramY 0.92 0.024], ...
        'FontSize',7.5,'BackgroundColor',PANEL,'ForegroundColor',CYAN);

    % ──────────── ACTION BUTTONS ────────────
    paramY = paramY - 0.042;
    mkBtn(pnl,'▶  PLAN PATH',[0.03 paramY 0.44 0.038],GRN,@planPathCB);
    mkBtn(pnl,'■  STOP',[0.50 paramY 0.46 0.038],RED,@(~,~)doStop());

    paramY = paramY - 0.042;
    mkBtn(pnl,'▶  ANIMATE WALK',[0.03 paramY 0.44 0.038],ACC,@animateWalkCB);
    mkBtn(pnl,'↻  RESET',[0.50 paramY 0.46 0.038],[0.40 0.42 0.50],@resetCB);

    % Animation speed
    paramY = paramY - 0.028;
    uicontrol(pnl,'Style','text','String','Anim Speed','Units','normalized', ...
        'Position',[0.03 paramY 0.22 0.020],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    animSpeedSld = uicontrol(pnl,'Style','slider','Min',1,'Max',8,'Value',3, ...
        'Units','normalized','Position',[0.26 paramY+0.003 0.50 0.016],'BackgroundColor',ACC);

    % ──────────── STATUS BAR ────────────
    paramY = paramY - 0.038;
    statusTxt = uicontrol(pnl,'Style','text','String','Ready — Add obstacles and press PLAN PATH', ...
        'Units','normalized','Position',[0.02 paramY 0.96 0.028], ...
        'FontSize',7.5,'HorizontalAlign','left', ...
        'BackgroundColor',BG3,'ForegroundColor',GRN);

    % Progress bar
    progBG = uipanel(pnl,'BorderType','none','BackgroundColor',[0.15 0.18 0.28], ...
        'Units','normalized','Position',[0.02 paramY-0.012 0.96 0.010]);
    progFG = uipanel(progBG,'BorderType','none','BackgroundColor',ACC, ...
        'Units','normalized','Position',[0 0 0.001 1]);

    % Stats
    paramY = paramY - 0.058;
    statsTxt = uicontrol(pnl,'Style','text', ...
        'String','Nodes: 0  |  Path: —  |  Length: —', ...
        'Units','normalized','Position',[0.02 paramY 0.96 0.040], ...
        'FontSize',7,'HorizontalAlign','left', ...
        'BackgroundColor',BG2,'ForegroundColor',WHT);

    % Footer
    uicontrol(pnl,'Style','text','String','C = SE(3) × R²⁴  ·  dim = 30  ·  RRT', ...
        'Units','normalized','Position',[0 0 1 0.018], ...
        'FontSize',7,'BackgroundColor',[0.10 0.14 0.26],'ForegroundColor',ACC);

    %% ================= INITIAL RENDER =================
    renderScene();

    %% ═══════════════════════════════════════════════════════
    %  CALLBACKS
    %% ═══════════════════════════════════════════════════════

    function addObstacleCB(~,~)
        types = {'box','sphere','cylinder'};
        tp = types{obsTypePop.Value};
        cx = str2double(obsXEdit.String);
        cy = str2double(obsYEdit.String);
        cz = str2double(obsZEdit.String);
        sx = str2double(obsSxEdit.String);
        sy = str2double(obsSyEdit.String);
        sz = str2double(obsSzEdit.String);
        if any(isnan([cx cy cz sx]))
            statusTxt.String = '⚠ Invalid obstacle parameters';
            statusTxt.ForegroundColor = RED; return;
        end
        obs.type = tp;
        obs.center = [cx cy cz];
        switch tp
            case 'box',      obs.params = [sx sy sz];
            case 'sphere',   obs.params = sx;
            case 'cylinder', obs.params = [sx sy]; % radius, height
        end
        obstacles(end+1) = obs;
        updateObsList();
        renderScene();
        statusTxt.String = sprintf('✓ Added %s obstacle at [%.2f, %.2f, %.2f]',tp,cx,cy,cz);
        statusTxt.ForegroundColor = GRN;
    end

    function deleteObstacleCB(~,~)
        idx = obsListBox.Value;
        if idx > 0 && idx <= numel(obstacles)
            obstacles(idx) = [];
            updateObsList();
            renderScene();
        end
    end

    function clearObstaclesCB(~,~)
        obstacles = struct('type',{},'center',{},'params',{});
        updateObsList();
        rrtNodes = []; rrtEdges = []; rrtPath = [];
        renderScene();
        statusTxt.String = 'Obstacles cleared'; statusTxt.ForegroundColor = DIM;
    end

    function updateObsList()
        strs = cell(numel(obstacles),1);
        for k = 1:numel(obstacles)
            o = obstacles(k);
            strs{k} = sprintf('#%d %s @ [%.2f,%.2f,%.2f]',k,o.type,o.center);
        end
        obsListBox.String = strs;
        obsListBox.Value = min(obsListBox.Value, max(1,numel(strs)));
    end

    function startSldCB(src,~)
        i = str2double(src.Tag(2));
        startCfg(i) = src.Value;
        startVal(i).String = sprintf('%.2f',src.Value);
        renderScene();
    end

    function goalSldCB(src,~)
        i = str2double(src.Tag(2));
        goalCfg(i) = src.Value;
        goalVal(i).String = sprintf('%.2f',src.Value);
        renderScene();
    end

    function updateParam(src, txt, fmt, ptype)
        v = src.Value;
        switch ptype
            case 'step', stepSize = v; txt.String = sprintf(fmt,v);
            case 'iter', maxIter = round(v); txt.String = sprintf('%d',maxIter);
            case 'bias', goalBias = v; txt.String = sprintf('%.0f%%',v*100);
            case 'tol',  goalTol = v; txt.String = sprintf(fmt,v);
        end
    end

    function doStop()
        stopFlag = true;
        statusTxt.String = '■ Stopped'; statusTxt.ForegroundColor = RED;
    end

    function resetCB(~,~)
        stopFlag = true;
        rrtNodes = []; rrtEdges = []; rrtPath = [];
        progFG.Position(3) = 0.001;
        statsTxt.String = 'Nodes: 0  |  Path: —  |  Length: —';
        statusTxt.String = 'Reset'; statusTxt.ForegroundColor = DIM;
        renderScene();
    end

    %% ═══════════════════════════════════════════════════════
    %  RRT PLANNING with REAL-TIME VISUALIZATION
    %% ═══════════════════════════════════════════════════════
    function planPathCB(~,~)
        if isPlanning, return; end
        isPlanning = true; stopFlag = false;
        rrtPath = [];

        % Read current params
        stepSize = stepSld.Value;
        maxIter  = round(iterSld.Value);
        goalBias = biasSld.Value;
        goalTol  = tolSld.Value;
        showTree = showTreeChk.Value;

        statusTxt.String = 'Planning... RRT tree growing';
        statusTxt.ForegroundColor = ORG;
        progFG.Position(3) = 0.001;

        % Check start and goal collision
        q_gait = utils.generateGaitAngles(0, q_home);
        if utils.checkRobotCollision(robot, startCfg, q_gait, obstacles)
            statusTxt.String = '⚠ Start configuration is in collision!';
            statusTxt.ForegroundColor = RED; isPlanning = false; return;
        end
        if utils.checkRobotCollision(robot, goalCfg, q_gait, obstacles)
            statusTxt.String = '⚠ Goal configuration is in collision!';
            statusTxt.ForegroundColor = RED; isPlanning = false; return;
        end

        % Initialize RRT: Node list (Nx6), parent index
        rrtNodes = startCfg;
        parents  = 0;  % root has no parent
        rrtEdges = zeros(0,2);
        goalReached = false;
        goalIdx = -1;

        % Render initial scene with start/goal markers
        renderScene();

        % Prepare overlay lines for real-time tree viz
        treeLineH = [];
        newNodeH  = [];
        pathLineH = [];

        vizInterval = max(1, floor(maxIter / 500)); % update every N iters

        for iter = 1:maxIter
            if stopFlag, break; end

            % Sample random config (with goal bias)
            if rand < goalBias
                qRand = goalCfg;
            else
                qRand = utils.sampleRandomConfig(ws_lo, ws_hi);
            end

            % Find nearest node
            dists = zeros(size(rrtNodes,1),1);
            for ni = 1:size(rrtNodes,1)
                dists(ni) = utils.configDistance(rrtNodes(ni,:), qRand);
            end
            [~, nearIdx] = min(dists);
            qNear = rrtNodes(nearIdx,:);

            % Steer toward random sample
            d = utils.configDistance(qNear, qRand);
            if d < 1e-6, continue; end
            if d > stepSize
                qNew = qNear + stepSize/d * (qRand - qNear);
            else
                qNew = qRand;
            end

            % Collision check along edge
            nCheck = max(3, ceil(utils.configDistance(qNear, qNew) / 0.015));
            edgeFree = true;
            for ci = 1:nCheck
                t = (ci-1)/(nCheck-1);
                qCheck = qNear + t*(qNew - qNear);
                q_g = utils.generateGaitAngles(0, q_home);
                if utils.checkRobotCollision(robot, qCheck, q_g, obstacles)
                    edgeFree = false; break;
                end
            end

            if ~edgeFree, continue; end

            % Add node
            rrtNodes(end+1,:) = qNew; %#ok<AGROW>
            parents(end+1) = nearIdx; %#ok<AGROW>
            rrtEdges(end+1,:) = [nearIdx, size(rrtNodes,1)]; %#ok<AGROW>

            % Update progress
            progFG.Position(3) = max(0.001, iter/maxIter);

            % ─── REAL-TIME TREE VISUALIZATION ───
            if showTree && mod(iter, vizInterval) == 0
                % Draw new edges since last update
                if ~isempty(treeLineH) && isvalid(treeLineH)
                    delete(treeLineH);
                end
                if ~isempty(newNodeH) && isvalid(newNodeH)
                    delete(newNodeH);
                end

                % Draw all tree edges
                edgeX = []; edgeY = []; edgeZ = [];
                for ei = 1:size(rrtEdges,1)
                    p1 = rrtNodes(rrtEdges(ei,1),:);
                    p2 = rrtNodes(rrtEdges(ei,2),:);
                    edgeX = [edgeX, p1(1), p2(1), NaN];
                    edgeY = [edgeY, p1(2), p2(2), NaN];
                    edgeZ = [edgeZ, p1(3), p2(3), NaN];
                end
                treeLineH = plot3(axR, edgeX, edgeY, edgeZ, '-', ...
                    'Color',[CYAN 0.35],'LineWidth',0.8);

                % Highlight newest node
                newNodeH = plot3(axR, qNew(1), qNew(2), qNew(3), 'o', ...
                    'MarkerSize',6,'MarkerFaceColor',GOLD, ...
                    'MarkerEdgeColor','none');

                nNodes = size(rrtNodes,1);
                statusTxt.String = sprintf('RRT growing... %d nodes  |  Iter %d/%d', nNodes, iter, maxIter);
                statsTxt.String = sprintf('Nodes: %d  |  Iter: %d / %d', nNodes, iter, maxIter);
                drawnow limitrate;
            end

            % Check if we reached the goal
            if utils.configDistance(qNew, goalCfg) <= goalTol
                goalReached = true;
                goalIdx = size(rrtNodes,1);
                break;
            end
        end

        % Extract path if goal reached
        if goalReached
            % Backtrace from goal to start
            pathIdx = goalIdx;
            while pathIdx > 0
                rrtPath = [rrtNodes(pathIdx,:); rrtPath]; %#ok<AGROW>
                pathIdx = parents(pathIdx);
            end

            % Smooth path
            statusTxt.String = 'Smoothing path...';
            statusTxt.ForegroundColor = TEAL;
            drawnow;
            rrtPath = utils.smoothPath(rrtPath, robot, q_home, obstacles, 80);

            pLen = 0;
            for pi2 = 2:size(rrtPath,1)
                pLen = pLen + utils.configDistance(rrtPath(pi2,:), rrtPath(pi2-1,:));
            end

            statusTxt.String = sprintf('✓ Path found! %d waypoints, length=%.3f m', size(rrtPath,1), pLen);
            statusTxt.ForegroundColor = GRN;
            statsTxt.String = sprintf('Nodes: %d  |  Path: %d pts  |  Length: %.3f m', ...
                size(rrtNodes,1), size(rrtPath,1), pLen);
            progFG.Position(3) = 1.0;

            % Draw final path
            renderScene();
            if ~isempty(treeLineH) && isvalid(treeLineH), delete(treeLineH); end
            if ~isempty(newNodeH) && isvalid(newNodeH), delete(newNodeH); end

            % Draw tree faintly
            if showTree
                edgeX = []; edgeY = []; edgeZ = [];
                for ei = 1:size(rrtEdges,1)
                    p1 = rrtNodes(rrtEdges(ei,1),:);
                    p2 = rrtNodes(rrtEdges(ei,2),:);
                    edgeX = [edgeX, p1(1), p2(1), NaN];
                    edgeY = [edgeY, p1(2), p2(2), NaN];
                    edgeZ = [edgeZ, p1(3), p2(3), NaN];
                end
                plot3(axR, edgeX, edgeY, edgeZ, '-', 'Color',[CYAN 0.18],'LineWidth',0.5);
            end

            % Draw path prominently
            plot3(axR, rrtPath(:,1), rrtPath(:,2), rrtPath(:,3), '-', ...
                'Color',GOLD,'LineWidth',3.5);
            plot3(axR, rrtPath(:,1), rrtPath(:,2), rrtPath(:,3), 'o', ...
                'MarkerSize',5,'MarkerFaceColor',GOLD,'MarkerEdgeColor',[0.3 0.2 0]);
            drawnow;
        else
            statusTxt.String = sprintf('✕ No path found after %d iterations', maxIter);
            statusTxt.ForegroundColor = RED;
            progFG.Position(3) = 1.0;
            renderScene();
            % Still draw the tree to show exploration
            if showTree && ~isempty(rrtEdges)
                edgeX = []; edgeY = []; edgeZ = [];
                for ei = 1:size(rrtEdges,1)
                    p1 = rrtNodes(rrtEdges(ei,1),:);
                    p2 = rrtNodes(rrtEdges(ei,2),:);
                    edgeX = [edgeX, p1(1), p2(1), NaN];
                    edgeY = [edgeY, p1(2), p2(2), NaN];
                    edgeZ = [edgeZ, p1(3), p2(3), NaN];
                end
                plot3(axR, edgeX, edgeY, edgeZ, '-', 'Color',[RED 0.30],'LineWidth',0.6);
            end
            drawnow;
        end

        isPlanning = false;
    end

    %% ═══════════════════════════════════════════════════════
    %  ANIMATE ROBOT WALKING ALONG PATH
    %% ═══════════════════════════════════════════════════════
    function animateWalkCB(~,~)
        if isempty(rrtPath)
            statusTxt.String = '⚠ No path to animate. Run PLAN PATH first.';
            statusTxt.ForegroundColor = RED; return;
        end
        if isAnimating, return; end
        isAnimating = true; stopFlag = false;
        nWaypoints = size(rrtPath,1);
        spd = round(animSpeedSld.Value);
        interpPerSeg = max(5, 20 - spd*2);  % frames between waypoints
        gaitFreq = 3.0;

        statusTxt.String = 'Animating robot walk...';
        statusTxt.ForegroundColor = ACC;

        totalFrames = (nWaypoints-1) * interpPerSeg;
        frameCount = 0;

        for seg = 1:(nWaypoints-1)
            if stopFlag, break; end
            c1 = rrtPath(seg,:);
            c2 = rrtPath(seg+1,:);

            for f = 1:interpPerSeg
                if stopFlag, break; end
                t = (f-1)/(interpPerSeg-1);
                cfg = c1 + t*(c2-c1);

                frameCount = frameCount + 1;
                phase = gaitFreq * frameCount / totalFrames;
                q_gait = utils.generateGaitAngles(phase, q_home);

                % Render robot at this config
                renderRobotAtConfig(cfg, q_gait);

                progFG.Position(3) = max(0.001, frameCount/totalFrames);
                statusTxt.String = sprintf('Walking... Waypoint %d/%d  Frame %d/%d', ...
                    seg, nWaypoints-1, frameCount, totalFrames);
                drawnow limitrate;
                pause(0.02);
            end
        end

        isAnimating = false;
        if ~stopFlag
            statusTxt.String = '✓ Walk animation complete!';
            statusTxt.ForegroundColor = GRN;
            progFG.Position(3) = 1.0;
        end
    end

    %% ═══════════════════════════════════════════════════════
    %  RENDERING
    %% ═══════════════════════════════════════════════════════
    function renderScene()
        cla(axR);

        % Ground plane
        gS = 1.2; gz = -0.33;
        patch(axR, gS*[-1 1 1 -1], gS*[-1 -1 1 1], [gz gz gz gz], ...
            'FaceColor',[0.08 0.10 0.15],'FaceAlpha',0.9,'EdgeColor','none');
        gv = -gS:0.1:gS;
        for g = gv
            plot3(axR,[g g],[-gS gS],[gz gz],'Color',[0.15 0.18 0.25 0.5],'LineWidth',0.4);
            plot3(axR,[-gS gS],[g g],[gz gz],'Color',[0.15 0.18 0.25 0.5],'LineWidth',0.4);
        end

        % World axes
        quiver3(axR,0,0,gz+0.01,0.12,0,0,'Color',[0.90 0.15 0.15],'LineWidth',2,'MaxHeadSize',0.4,'AutoScale','off');
        quiver3(axR,0,0,gz+0.01,0,0.12,0,'Color',[0.15 0.80 0.20],'LineWidth',2,'MaxHeadSize',0.4,'AutoScale','off');
        quiver3(axR,0,0,gz+0.01,0,0,0.12,'Color',[0.15 0.40 0.95],'LineWidth',2,'MaxHeadSize',0.4,'AutoScale','off');

        % Draw obstacles
        for oi = 1:numel(obstacles)
            drawObstacle(obstacles(oi));
        end

        % Draw start ghost robot
        q_gait = utils.generateGaitAngles(0, q_home);
        drawGhostRobot(startCfg, q_gait, [0.15 0.85 0.40 0.35], 'START');

        % Draw goal ghost robot
        drawGhostRobot(goalCfg, q_gait, [0.90 0.20 0.20 0.35], 'GOAL');

        % Draw path if exists
        if ~isempty(rrtPath)
            plot3(axR, rrtPath(:,1), rrtPath(:,2), rrtPath(:,3), '-', ...
                'Color',GOLD,'LineWidth',3);
            plot3(axR, rrtPath(:,1), rrtPath(:,2), rrtPath(:,3), 'o', ...
                'MarkerSize',4,'MarkerFaceColor',GOLD,'MarkerEdgeColor',[0.3 0.2 0]);
        end

        % Axes styling
        set(axR,'Color',[0.04 0.05 0.10],'GridColor',[0.18 0.22 0.30],'GridAlpha',0.6, ...
            'XColor',[0.35 0.40 0.55],'YColor',[0.35 0.40 0.55],'ZColor',[0.35 0.40 0.55]);
        grid(axR,'on'); axis(axR,'equal');
        set(axR,'XLim',[-0.50 1.20],'YLim',[-0.70 0.70],'ZLim',[-0.40 0.50]);
        view(axR,145,25);
        xlabel(axR,'X (m)','FontWeight','bold');
        ylabel(axR,'Y (m)','FontWeight','bold');
        zlabel(axR,'Z (m)','FontWeight','bold');
        camlight(axR,'headlight'); camlight(axR,'left');
        lighting(axR,'gouraud');
        title(axR,'RRT Path Planning — Octapod SE(3)','Color',WHT,'FontSize',12);
        rotate3d(axR,'on');
        drawnow;
    end

    function renderRobotAtConfig(cfg, q_gait)
        cla(axR);

        % Ground
        gS=1.2; gz=-0.33;
        patch(axR,gS*[-1 1 1 -1],gS*[-1 -1 1 1],[gz gz gz gz], ...
            'FaceColor',[0.08 0.10 0.15],'FaceAlpha',0.9,'EdgeColor','none');
        gv=-gS:0.1:gS;
        for g=gv
            plot3(axR,[g g],[-gS gS],[gz gz],'Color',[0.15 0.18 0.25 0.5],'LineWidth',0.4);
            plot3(axR,[-gS gS],[g g],[gz gz],'Color',[0.15 0.18 0.25 0.5],'LineWidth',0.4);
        end

        % Obstacles
        for oi=1:numel(obstacles), drawObstacle(obstacles(oi)); end

        % Path trail
        if ~isempty(rrtPath)
            plot3(axR,rrtPath(:,1),rrtPath(:,2),rrtPath(:,3),'-','Color',[GOLD 0.5],'LineWidth',2);
        end

        % Robot
        show(robot,q_gait,'Parent',axR,'PreservePlot',false,'Visuals','on','Frames','off');
        T = trvec2tform(cfg(1:3))*eul2tform(deg2rad(cfg(4:6)),'ZYX');
        hg = hgtransform('Parent',axR,'Matrix',T);
        ch = axR.Children;
        set(ch(ch~=hg),'Parent',hg);

        % Current position marker
        plot3(axR,cfg(1),cfg(2),cfg(3)+0.06,'v','MarkerSize',10,...
            'MarkerFaceColor',GOLD,'MarkerEdgeColor','k','LineWidth',1.2);

        % Axes styling
        set(axR,'Color',[0.04 0.05 0.10],'GridColor',[0.18 0.22 0.30]);
        grid(axR,'on'); axis(axR,'equal');
        cx=cfg(1); cy=cfg(2);
        set(axR,'XLim',[cx-0.40 cx+0.40],'YLim',[cy-0.40 cy+0.40],'ZLim',[-0.40 0.35]);
        view(axR,145,28);
        xlabel(axR,'X (m)'); ylabel(axR,'Y (m)'); zlabel(axR,'Z (m)');
        camlight(axR,'headlight'); camlight(axR,'left'); lighting(axR,'gouraud');
        title(axR,sprintf('Walking along path — [%.2f, %.2f, %.2f]',cfg(1),cfg(2),cfg(3)),...
            'Color',WHT,'FontSize',11);
        rotate3d(axR,'on');
    end

    function drawObstacle(obs)
        switch obs.type
            case 'box'
                drawBox3D(axR, obs.center, obs.params, [0.90 0.30 0.20], 0.45);
            case 'sphere'
                drawSphere3D(axR, obs.center, obs.params, [0.90 0.30 0.20], 0.40);
            case 'cylinder'
                drawCylinder3D(axR, obs.center, obs.params(1), obs.params(2), [0.90 0.30 0.20], 0.40);
        end
    end

    function drawGhostRobot(cfg, q_gait, clr, label)
        % Draw a semi-transparent marker at start/goal position
        plot3(axR, cfg(1), cfg(2), cfg(3), 'o', 'MarkerSize',18, ...
            'MarkerFaceColor',clr(1:3),'MarkerEdgeColor',clr(1:3)*0.6, ...
            'LineWidth',2);
        text(axR, cfg(1), cfg(2), cfg(3)+0.08, label, ...
            'Color',clr(1:3),'FontSize',9,'FontWeight','bold', ...
            'HorizontalAlignment','center');
        % Draw a small footprint showing body extent
        th = linspace(0,2*pi,30);
        r = 0.12;
        plot3(axR, cfg(1)+r*cos(th), cfg(2)+r*sin(th), ...
            repmat(cfg(3),1,30), '-','Color',[clr(1:3) 0.5],'LineWidth',1.5);
    end

    function closeFig(~,~)
        stopFlag = true; pause(0.05); delete(fig);
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  3D PRIMITIVE DRAWING HELPERS
%% ═══════════════════════════════════════════════════════════════════════
function drawBox3D(ax, center, dims, clr, alpha)
    x = center(1); y = center(2); z = center(3);
    dx = dims(1)/2; dy = dims(2)/2; dz = dims(3)/2;
    verts = [x-dx y-dy z-dz; x+dx y-dy z-dz; x+dx y+dy z-dz; x-dx y+dy z-dz;
             x-dx y-dy z+dz; x+dx y-dy z+dz; x+dx y+dy z+dz; x-dx y+dy z+dz];
    faces = [1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8; 1 2 3 4; 5 6 7 8];
    patch(ax,'Vertices',verts,'Faces',faces, ...
        'FaceColor',clr,'FaceAlpha',alpha, ...
        'EdgeColor',clr*0.5,'LineWidth',1.2,'LineStyle','-');
end

function drawSphere3D(ax, center, radius, clr, alpha)
    [X,Y,Z] = sphere(20);
    surf(ax, center(1)+radius*X, center(2)+radius*Y, center(3)+radius*Z, ...
        'FaceColor',clr,'FaceAlpha',alpha,'EdgeColor',clr*0.5,'EdgeAlpha',0.15);
end

function drawCylinder3D(ax, center, radius, height, clr, alpha)
    [X,Y,Z] = cylinder(radius, 24);
    Z = Z * height - height/2;
    surf(ax, center(1)+X, center(2)+Y, center(3)+Z, ...
        'FaceColor',clr,'FaceAlpha',alpha,'EdgeColor',clr*0.5,'EdgeAlpha',0.15);
    % Caps
    th = linspace(0,2*pi,25);
    for zOff = [-height/2, height/2]
        fill3(ax, center(1)+radius*cos(th), center(2)+radius*sin(th), ...
            repmat(center(3)+zOff,1,25), clr,'FaceAlpha',alpha,'EdgeColor',clr*0.5);
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  UI HELPER FUNCTIONS
%% ═══════════════════════════════════════════════════════════════════════
function h = mkBtn(p, s, pos, bg, cb)
    h = uicontrol(p,'Style','pushbutton','String',s,'Units','normalized','Position',pos, ...
        'FontSize',9,'FontWeight','bold','BackgroundColor',bg,'ForegroundColor',[1 1 1],'Callback',cb);
end

function mkHdr(p, s, y, bg, fg)
    uicontrol(p,'Style','text','String',s,'Units','normalized','Position',[0 y 1 0.022], ...
        'FontSize',8,'FontWeight','bold','HorizontalAlign','left','BackgroundColor',bg,'ForegroundColor',fg);
end
