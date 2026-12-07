% ═══════════════════════════════════════════════════════════════════════
%  OCTAPOD PATH PLANNER — RRT* (Asymptotically Optimal RRT)
%
%  Interactive GUI with:
%    • Obstacle editor (box, sphere, cylinder)
%    • Start & goal SE(3) configuration
%    • RRT* with near-neighbor rewiring for path optimality
%    • REAL-TIME visualization: tree growth, rewiring edges, cost graph
%    • "Continue Optimizing" to run more iterations after first path
%    • Smooth robot walking animation along the optimal path
%
%  Requires: Robotics System Toolbox, octapod_utils.m
% ═══════════════════════════════════════════════════════════════════════

function octapod_PathPlanner_RRTstar()

    utils = octapod_utils();
    robot = utils.buildOctapodRobot();
    q_home = homeConfiguration(robot);

    %% ================= STATE =================
    obstacles = struct('type',{},'center',{},'params',{});
    startCfg = [0 0 0 0 0 0];
    goalCfg  = [0.60 0 0 0 0 0];
    rrtNodes = []; rrtParents = []; rrtCosts = [];
    rrtPath = []; bestCost = inf;
    stopFlag = false; isPlanning = false; isAnimating = false;
    costHistory = [];
    totalItersDone = 0;   % FIX B9: global iteration counter for cost history X-axis

    stepSize   = 0.05;
    maxIter    = 3000;
    goalBias   = 0.12;
    goalTol    = 0.06;
    rewireR    = 0.15;   % rewire radius

    ws_lo = [-0.30 -0.50 -0.10 -20 -15 -90];
    ws_hi = [ 1.00  0.50  0.20  20  15  90];

    %% ================= COLORS (White / Light Theme) =================
    BG    = [0.94 0.94 0.96];   % Figure background
    PANEL = [0.96 0.96 0.98];   % Side panel background
    BG2   = [0.92 0.93 0.95];   % Listbox / stats background
    BG3   = [0.90 0.91 0.94];   % Status bar background
    ACC   = [0.50 0.20 0.75];   % Accent (purple)
    GRN   = [0.10 0.70 0.40];   % Green
    RED   = [0.85 0.20 0.20];   % Red
    ORG   = [0.90 0.50 0.10];   % Orange
    PUR   = [0.55 0.25 0.75];   % Purple
    TEAL  = [0.00 0.60 0.60];   % Teal
    WHT   = [0.15 0.15 0.20];   % Dark text on light bg
    DIM   = [0.45 0.48 0.55];   % Dim text
    GOLD  = [0.85 0.65 0.05];   % Gold for path
    CYAN  = [0.10 0.55 0.70];   % Cyan for nodes
    LIME  = [0.35 0.70 0.15];   % Lime highlight
    TXT   = [0.20 0.22 0.30];   % General text color

    %% ================= FIGURE =================
    fig = figure('Name','OCTAPOD · RRT* Optimal Path Planner · SE(3)×R²⁴', ...
        'NumberTitle','off','Color',BG, ...
        'Position',[25 25 1700 920],'CloseRequestFcn',@closeFig, ...
        'MenuBar','none','ToolBar','none');

    % 3D Viewport (upper right)
    axR = axes('Parent',fig,'Units','normalized','Position',[0.275 0.32 0.72 0.67]);
    hold(axR,'on'); rotate3d(axR,'on');

    % Cost convergence graph (lower right)
    axCost = axes('Parent',fig,'Units','normalized','Position',[0.30 0.03 0.66 0.26]);
    hold(axCost,'on');
    set(axCost,'Color',[0.97 0.97 0.98],'XColor',DIM,'YColor',DIM,'GridColor',[0.80 0.82 0.85]);
    grid(axCost,'on');
    xlabel(axCost,'Iteration','Color',DIM);
    ylabel(axCost,'Best Path Cost','Color',DIM);
    title(axCost,'Cost Convergence','Color',[0.10 0.20 0.50],'FontSize',10);

    %% ================= LEFT PANEL =================
    pnl = uipanel(fig,'Title','','BorderType','none','BackgroundColor',PANEL, ...
        'Units','normalized','Position',[0 0 0.27 1]);

    % Header
    uicontrol(pnl,'Style','text','String','  ⬡ RRT* OPTIMAL PLANNER', ...
        'Units','normalized','Position',[0 0.965 1 0.033], ...
        'FontSize',11,'FontWeight','bold','HorizontalAlign','left', ...
        'BackgroundColor',ACC,'ForegroundColor',[1 1 1]);
    uicontrol(pnl,'Style','text','String','  Asymptotically Optimal RRT  ·  SE(3) Workspace', ...
        'Units','normalized','Position',[0 0.945 1 0.018], ...
        'FontSize',7,'FontWeight','bold','HorizontalAlign','left', ...
        'BackgroundColor',[0.92 0.90 0.96],'ForegroundColor',ACC);

    % ── OBSTACLE EDITOR ──
    mkHdr(pnl,'  OBSTACLE EDITOR',0.920,[0.95 0.92 0.88],ORG);
    obsTypeStr = {'Box','Sphere','Cylinder'};
    uicontrol(pnl,'Style','text','String','Type:','Units','normalized', ...
        'Position',[0.03 0.894 0.14 0.020],'FontSize',8,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsTypePop = uicontrol(pnl,'Style','popupmenu','String',obsTypeStr, ...
        'Units','normalized','Position',[0.18 0.892 0.35 0.026],'FontSize',8);
    uicontrol(pnl,'Style','text','String','Pos X','Units','normalized', ...
        'Position',[0.03 0.866 0.12 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsXEdit = uicontrol(pnl,'Style','edit','String','0.35','Units','normalized', ...
        'Position',[0.16 0.864 0.13 0.024],'FontSize',8);
    uicontrol(pnl,'Style','text','String','Y','Units','normalized', ...
        'Position',[0.31 0.866 0.05 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsYEdit = uicontrol(pnl,'Style','edit','String','0.00','Units','normalized', ...
        'Position',[0.37 0.864 0.13 0.024],'FontSize',8);
    uicontrol(pnl,'Style','text','String','Z','Units','normalized', ...
        'Position',[0.52 0.866 0.05 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsZEdit = uicontrol(pnl,'Style','edit','String','0.00','Units','normalized', ...
        'Position',[0.58 0.864 0.13 0.024],'FontSize',8);

    uicontrol(pnl,'Style','text','String','Size','Units','normalized', ...
        'Position',[0.03 0.838 0.10 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsSxEdit = uicontrol(pnl,'Style','edit','String','0.10','Units','normalized', ...
        'Position',[0.03 0.814 0.13 0.024],'FontSize',8);
    obsSyEdit = uicontrol(pnl,'Style','edit','String','0.25','Units','normalized', ...
        'Position',[0.18 0.814 0.13 0.024],'FontSize',8);
    obsSzEdit = uicontrol(pnl,'Style','edit','String','0.30','Units','normalized', ...
        'Position',[0.33 0.814 0.13 0.024],'FontSize',8);

    mkBtn(pnl,'+ Add',[0.50 0.814 0.23 0.028],ORG,@addObstacleCB);
    mkBtn(pnl,'✕ Clear',[0.75 0.814 0.22 0.028],RED,@clearObstaclesCB);

    obsListBox = uicontrol(pnl,'Style','listbox','String',{}, ...
        'Units','normalized','Position',[0.03 0.752 0.70 0.054],'FontSize',7, ...
        'BackgroundColor',BG2,'ForegroundColor',TXT);
    mkBtn(pnl,'Del',[0.76 0.770 0.20 0.028],[0.70 0.20 0.20],@deleteObstacleCB);

    % ── START / GOAL ──
    mkHdr(pnl,'  START & GOAL',0.728,[0.88 0.94 0.90],GRN);
    labels = {'X','Y','Z','Yaw','Pitch','Roll'};  % FIX B14: match ZYX eul2tform order
    sLo = [-0.30 -0.50 -0.10 -180 -20 -30];
    sHi = [1.00 0.50 0.20 180 20 30];
    startSld = gobjects(6,1); goalSld = gobjects(6,1);
    startValH = gobjects(6,1); goalValH = gobjects(6,1);
    sH=0.024;
    for i=1:6
        yP = 0.726 - i*sH;
        uicontrol(pnl,'Style','text','String',labels{i},'Units','normalized', ...
            'Position',[0.03 yP+0.002 0.10 0.016],'FontSize',6,'BackgroundColor',PANEL,'ForegroundColor',DIM);
        startSld(i)=uicontrol(pnl,'Style','slider','Min',sLo(i),'Max',sHi(i),'Value',startCfg(i), ...
            'Units','normalized','Position',[0.14 yP+0.004 0.18 0.014], ...
            'Tag',sprintf('s%d',i),'Callback',@startSldCB,'BackgroundColor',GRN);
        startValH(i)=uicontrol(pnl,'Style','text','String',sprintf('%.2f',startCfg(i)), ...
            'Units','normalized','Position',[0.33 yP 0.12 0.018], ...
            'FontSize',6,'BackgroundColor',PANEL,'ForegroundColor',GRN);
        goalSld(i)=uicontrol(pnl,'Style','slider','Min',sLo(i),'Max',sHi(i),'Value',goalCfg(i), ...
            'Units','normalized','Position',[0.51 yP+0.004 0.18 0.014], ...
            'Tag',sprintf('g%d',i),'Callback',@goalSldCB,'BackgroundColor',RED);
        goalValH(i)=uicontrol(pnl,'Style','text','String',sprintf('%.2f',goalCfg(i)), ...
            'Units','normalized','Position',[0.70 yP 0.12 0.018], ...
            'FontSize',6,'BackgroundColor',PANEL,'ForegroundColor',RED);
    end

    % ── RRT* PARAMETERS ──
    yBase = 0.726 - 6*sH - 0.016;
    mkHdr(pnl,'  RRT* PARAMETERS',yBase,[0.92 0.90 0.96],PUR);

    pY = yBase-0.028;
    uicontrol(pnl,'Style','text','String','Step Size','Units','normalized', ...
        'Position',[0.03 pY 0.20 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    stepSld=uicontrol(pnl,'Style','slider','Min',0.01,'Max',0.15,'Value',stepSize, ...
        'Units','normalized','Position',[0.24 pY+0.002 0.40 0.014],'BackgroundColor',PUR);
    stepTxt=uicontrol(pnl,'Style','text','String',sprintf('%.3f',stepSize), ...
        'Units','normalized','Position',[0.66 pY 0.30 0.018], ...
        'FontSize',7,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',[0.15 0.40 0.65]);
    set(stepSld,'Callback',@(s,~)set(stepTxt,'String',sprintf('%.3f',s.Value)));

    pY=pY-0.026;
    uicontrol(pnl,'Style','text','String','Max Iter','Units','normalized', ...
        'Position',[0.03 pY 0.20 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    iterSld=uicontrol(pnl,'Style','slider','Min',100,'Max',10000,'Value',maxIter, ...
        'Units','normalized','Position',[0.24 pY+0.002 0.40 0.014],'BackgroundColor',PUR);
    iterTxt=uicontrol(pnl,'Style','text','String',sprintf('%d',maxIter), ...
        'Units','normalized','Position',[0.66 pY 0.30 0.018], ...
        'FontSize',7,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',[0.15 0.40 0.65]);
    set(iterSld,'Callback',@(s,~)set(iterTxt,'String',sprintf('%d',round(s.Value))));

    pY=pY-0.026;
    uicontrol(pnl,'Style','text','String','Goal Bias','Units','normalized', ...
        'Position',[0.03 pY 0.20 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    biasSld=uicontrol(pnl,'Style','slider','Min',0,'Max',0.40,'Value',goalBias, ...
        'Units','normalized','Position',[0.24 pY+0.002 0.40 0.014],'BackgroundColor',PUR);
    biasTxt=uicontrol(pnl,'Style','text','String',sprintf('%.0f%%',goalBias*100), ...
        'Units','normalized','Position',[0.66 pY 0.30 0.018], ...
        'FontSize',7,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',[0.15 0.40 0.65]);
    set(biasSld,'Callback',@(s,~)set(biasTxt,'String',sprintf('%.0f%%',s.Value*100)));

    pY=pY-0.026;
    uicontrol(pnl,'Style','text','String','Rewire Radius','Units','normalized', ...
        'Position',[0.03 pY 0.20 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    rewireSld=uicontrol(pnl,'Style','slider','Min',0.05,'Max',0.40,'Value',rewireR, ...
        'Units','normalized','Position',[0.24 pY+0.002 0.40 0.014],'BackgroundColor',PUR);
    rewireTxt=uicontrol(pnl,'Style','text','String',sprintf('%.3f',rewireR), ...
        'Units','normalized','Position',[0.66 pY 0.30 0.018], ...
        'FontSize',7,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',[0.15 0.40 0.65]);
    set(rewireSld,'Callback',@(s,~)set(rewireTxt,'String',sprintf('%.3f',s.Value)));

    pY=pY-0.024;
    showTreeChk = uicontrol(pnl,'Style','checkbox','String',' Show tree & rewiring', ...
        'Value',1,'Units','normalized','Position',[0.03 pY 0.92 0.022], ...
        'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',CYAN);

    % ── ACTION BUTTONS ──
    pY=pY-0.038;
    mkBtn(pnl,'▶  PLAN (RRT*)',[0.03 pY 0.44 0.034],GRN,@planPathCB);
    mkBtn(pnl,'■  STOP',[0.50 pY 0.46 0.034],RED,@(~,~)doStop());
    pY=pY-0.036;
    mkBtn(pnl,'⟳  Continue Optimizing',[0.03 pY 0.57 0.034],PUR,@continueCB);
    mkBtn(pnl,'↻  RESET',[0.63 pY 0.33 0.034],[0.50 0.52 0.58],@resetCB);
    pY=pY-0.036;
    mkBtn(pnl,'▶  ANIMATE WALK',[0.03 pY 0.92 0.034],[0.15 0.45 0.85],@animateWalkCB);

    pY=pY-0.026;
    uicontrol(pnl,'Style','text','String','Anim Speed','Units','normalized', ...
        'Position',[0.03 pY 0.20 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    animSpeedSld = uicontrol(pnl,'Style','slider','Min',1,'Max',8,'Value',3, ...
        'Units','normalized','Position',[0.24 pY+0.002 0.50 0.014],'BackgroundColor',[0.15 0.45 0.85]);

    % ── STATUS ──
    pY=pY-0.034;
    statusTxt=uicontrol(pnl,'Style','text','String','Ready — Add obstacles, set start/goal, press PLAN', ...
        'Units','normalized','Position',[0.02 pY 0.96 0.026], ...
        'FontSize',7,'HorizontalAlign','left','BackgroundColor',BG3,'ForegroundColor',GRN);
    progBG=uipanel(pnl,'BorderType','none','BackgroundColor',[0.82 0.84 0.88], ...
        'Units','normalized','Position',[0.02 pY-0.010 0.96 0.008]);
    progFG=uipanel(progBG,'BorderType','none','BackgroundColor',ACC, ...
        'Units','normalized','Position',[0 0 0.001 1]);

    pY=pY-0.052;
    statsTxt=uicontrol(pnl,'Style','text', ...
        'String','Nodes: 0  |  Cost: —  |  Rewires: 0', ...
        'Units','normalized','Position',[0.02 pY 0.96 0.036], ...
        'FontSize',7,'HorizontalAlign','left','BackgroundColor',BG2,'ForegroundColor',TXT);

    uicontrol(pnl,'Style','text','String','C = SE(3) × R²⁴  ·  dim = 30  ·  RRT*', ...
        'Units','normalized','Position',[0 0 1 0.016], ...
        'FontSize',7,'BackgroundColor',[0.92 0.90 0.96],'ForegroundColor',ACC);

    renderScene();

    %% ═══════════════════════════════════════════════════════
    %  CALLBACKS
    %% ═══════════════════════════════════════════════════════
    function addObstacleCB(~,~)
        types={'box','sphere','cylinder'}; tp=types{obsTypePop.Value};
        cx=str2double(obsXEdit.String); cy=str2double(obsYEdit.String); cz=str2double(obsZEdit.String);
        sx=str2double(obsSxEdit.String); sy=str2double(obsSyEdit.String); sz=str2double(obsSzEdit.String);
        if any(isnan([cx cy cz sx])), statusTxt.String='⚠ Invalid params'; statusTxt.ForegroundColor=RED; return; end
        obs.type=tp; obs.center=[cx cy cz];
        switch tp, case 'box', obs.params=[sx sy sz]; case 'sphere', obs.params=sx; case 'cylinder', obs.params=[sx sy]; end
        obstacles(end+1)=obs; updateObsList(); renderScene();
        statusTxt.String=sprintf('✓ Added %s',tp); statusTxt.ForegroundColor=GRN;
    end
    function deleteObstacleCB(~,~)
        idx=obsListBox.Value;
        if idx>0&&idx<=numel(obstacles), obstacles(idx)=[]; updateObsList(); renderScene(); end
    end
    function clearObstaclesCB(~,~)
        obstacles=struct('type',{},'center',{},'params',{});
        updateObsList();
        rrtNodes=[]; rrtParents=[]; rrtCosts=[]; rrtPath=[]; costHistory=[];
        totalItersDone=0;
        cla(axCost); renderScene();
        statusTxt.String='Cleared'; statusTxt.ForegroundColor=DIM;
    end
    function updateObsList()
        strs=cell(numel(obstacles),1);
        for k=1:numel(obstacles), o=obstacles(k); strs{k}=sprintf('#%d %s @[%.2f,%.2f,%.2f]',k,o.type,o.center); end
        obsListBox.String=strs; obsListBox.Value=min(obsListBox.Value,max(1,numel(strs)));
    end
    function startSldCB(src,~), i=str2double(src.Tag(2:end)); startCfg(i)=src.Value; startValH(i).String=sprintf('%.2f',src.Value); renderScene(); end
    function goalSldCB(src,~), i=str2double(src.Tag(2:end)); goalCfg(i)=src.Value; goalValH(i).String=sprintf('%.2f',src.Value); renderScene(); end
    function doStop(), stopFlag=true; statusTxt.String='■ Stopped'; statusTxt.ForegroundColor=RED; end
    function resetCB(~,~)
        stopFlag=true; rrtNodes=[]; rrtParents=[]; rrtCosts=[]; rrtPath=[];
        costHistory=[]; bestCost=inf; totalItersDone=0;
        cla(axCost); progFG.Position(3)=0.001;
        statsTxt.String='Nodes: 0  |  Cost: —  |  Rewires: 0';
        statusTxt.String='Reset'; statusTxt.ForegroundColor=DIM; renderScene();
    end
    function continueCB(~,~)
        if isempty(rrtNodes), statusTxt.String='⚠ Run PLAN first'; statusTxt.ForegroundColor=RED; return; end
        runRRTstar(round(iterSld.Value), true);
    end

    %% ═══════════════════════════════════════════════════════
    %  RRT* PLANNING ENGINE
    %  — Vectorized distance computation
    %  — Persistent visualization handles (no renderScene in loop)
    %  — Tree edges derived from rrtParents (no rrtEdges array)
    %  — Pre-allocated arrays for rrtNodes/rrtParents/rrtCosts
    %  — Global iteration counter for correct cost plot continuations
    %% ═══════════════════════════════════════════════════════
    function planPathCB(~,~)
        if isPlanning, return; end
        rrtNodes=[]; rrtParents=[]; rrtCosts=[]; rrtPath=[];
        costHistory=[]; bestCost=inf; totalItersDone=0;
        cla(axCost);
        rrtNodes=startCfg; rrtParents=0; rrtCosts=0;
        runRRTstar(round(iterSld.Value), false);
    end

    function runRRTstar(nIter, isContinuation)
        isPlanning=true; stopFlag=false;
        stepSize=stepSld.Value; goalBias=biasSld.Value;
        goalTol=0.06; rewireR=rewireSld.Value;
        showTree=showTreeChk.Value;
        totalRewires=0;
        
        % Sweep volume for legs across a full gait cycle
        bodySpheresBase = [];
        for ph = 0:0.25:0.75
            q_gait = utils.generateGaitAngles(ph, q_home);
            sphs = utils.getBodySpheres(robot, q_gait);
            bodySpheresBase = [bodySpheresBase; sphs(2:end,:)]; % Add legs
        end
        bodySpheresBase = [sphs(1,:); bodySpheresBase]; % Add chassis once

        if ~isContinuation
            if fastCollision(startCfg, bodySpheresBase, obstacles, utils)
                statusTxt.String='⚠ Start in collision!'; statusTxt.ForegroundColor=RED; isPlanning=false; return;
            end
            if fastCollision(goalCfg, bodySpheresBase, obstacles, utils)
                statusTxt.String='⚠ Goal in collision!'; statusTxt.ForegroundColor=RED; isPlanning=false; return;
            end
        end

        % Initial full scene render (once per planning call)
        renderScene();

        % Create persistent visualization handles — updated via set() in loop
        hTree = plot3(axR, nan, nan, nan, '-', 'Color', [CYAN 0.25], 'LineWidth', 0.5);
        hPathViz = plot3(axR, nan, nan, nan, '-', 'Color', GOLD, 'LineWidth', 3);
        hNewNode = plot3(axR, nan, nan, nan, 'o', 'MarkerSize', 5, ...
            'MarkerFaceColor', LIME, 'MarkerEdgeColor', 'none');
        hCostLine = plot(axCost, nan, nan, '-o', 'Color', GOLD, 'LineWidth', 2, ...
            'MarkerSize', 4, 'MarkerFaceColor', GOLD);

        vizInterval=max(1,floor(nIter/150));
        statusTxt.String='RRT* planning...'; statusTxt.ForegroundColor=ORG;

        % Distance weight vectors (sourced from shared utils)
        wXYZ = utils.distWXYZ;
        wRot = utils.distWRot;
        cspaceDim = 6;         % SE(3) dimension for adaptive radius
        maxNearNeighbors = 40; % cap to prevent per-iteration blowup

        % (Arrays grow dynamically; MATLAB amortises reallocation automatically)

        for iter=1:nIter
            if stopFlag, break; end

            % FIX B9: Track global iteration count for cost plot X-axis
            globalIter = totalItersDone + iter;

            % Sample
            if rand<goalBias, qRand=goalCfg;
            else, qRand=utils.sampleRandomConfig(ws_lo,ws_hi); end

            % Nearest — VECTORIZED (replaces per-element loop)
            nN=size(rrtNodes,1);
            diffAll = rrtNodes - qRand;
            wdAll = diffAll(:,1:3) .* wXYZ;
            dists = sqrt(sum(wdAll.^2, 2)) + sqrt(sum(diffAll(:,4:6).^2, 2)) * wRot;
            [~,nearIdx]=min(dists);
            qNear=rrtNodes(nearIdx,:);

            % Steer
            d=utils.configDistance(qNear,qRand);
            if d<1e-6, continue; end
            if d > stepSize
                t = stepSize / d;
                qNew = qNear;
                qNew(1:3) = qNear(1:3) + t*(qRand(1:3)-qNear(1:3));
                diffAng = qRand(4:6) - qNear(4:6);
                diffAng = mod(diffAng + 180, 360) - 180;
                qNew(4:6) = mod(qNear(4:6) + t*diffAng + 180, 360) - 180;
            else
                qNew = qRand;
            end



            % Edge collision check (qNear → qNew)
            nCheck=max(3,ceil(utils.configDistance(qNear,qNew)/0.015));
            edgeFree=true;
            for ci=1:nCheck
                t2=(ci-1)/(nCheck-1);
                qC=qNear+t2*(qNew-qNear);
                if fastCollision(qC, bodySpheresBase, obstacles, utils), edgeFree=false; break; end
            end
            if ~edgeFree, continue; end

            % ── RRT* NEAR NEIGHBORS — ADAPTIVE RADIUS ──
            % FIX B3: Correct RRT* radius formula.
            % gamma_star for unit hypercube: gamma = 2*(1+1/d)^(1/d) * (vol/zeta_d)^(1/d)
            % Use rewireR as the gamma constant (user-tunable) and apply standard shrinkage.
            % The formula r_n = gamma*(log(n)/n)^(1/d) is correct but for small n it gives
            % values > rewireR, so we cap at rewireR from above and at step*0.5 from below.
            if nN > 1
                % Compute proper RRT* gamma correctly accounting for volume constraints
                lensXYZ = ws_hi(1:3) - ws_lo(1:3);
                lensRot = (ws_hi(4:6) - ws_lo(4:6)) * wRot;
                vol = prod(lensXYZ) * prod(lensRot);
                zeta_d = (pi^3) / 6; % Volume of unit 6D ball
                gammaRRT = 2 * (1 + 1/cspaceDim)^(1/cspaceDim) * (vol / zeta_d)^(1/cspaceDim);
                
                rrtStarR = gammaRRT * (log(nN+1)/(nN+1))^(1/cspaceDim);
                adaptiveR = min(rewireR, max(rrtStarR, stepSize * 0.8));
            else
                adaptiveR = rewireR;
            end

            diffNew = rrtNodes - qNew;
            wdNew = diffNew(:,1:3) .* wXYZ;
            nearDists = sqrt(sum(wdNew.^2, 2)) + sqrt(sum(diffNew(:,4:6).^2, 2)) * wRot;
            nearIdxs = find(nearDists < adaptiveR);

            % Cap neighbor count to prevent worst-case slowdown
            if numel(nearIdxs) > maxNearNeighbors
                [~, sortOrder] = sort(nearDists(nearIdxs));
                nearIdxs = nearIdxs(sortOrder(1:maxNearNeighbors));
            end

            bestParent = nearIdx;
            bestNewCost = rrtCosts(nearIdx) + utils.configDistance(qNear,qNew);

            % Choose best parent from near neighbors
            for ki=1:numel(nearIdxs)
                ni2=nearIdxs(ki);
                candidateCost = rrtCosts(ni2) + utils.configDistance(rrtNodes(ni2,:),qNew);
                if candidateCost < bestNewCost
                    % Check edge collision for candidate parent
                    nC2=max(3,ceil(utils.configDistance(rrtNodes(ni2,:),qNew)/0.015));
                    ef2=true;
                    for ci2=1:nC2
                        t3=(ci2-1)/(nC2-1);
                        qC2=rrtNodes(ni2,:)+t3*(qNew-rrtNodes(ni2,:));
                        if fastCollision(qC2, bodySpheresBase, obstacles, utils), ef2=false; break; end
                    end
                    if ef2
                        bestParent=ni2; bestNewCost=candidateCost;
                    end
                end
            end

            % Add node (no rrtEdges — tree structure is fully encoded by rrtParents)
            newIdx=nN+1;
            rrtNodes(newIdx,:)=qNew;
            rrtParents(newIdx)=bestParent;
            rrtCosts(newIdx)=bestNewCost;

            % ── REWIRING ──
            for ki=1:numel(nearIdxs)
                ni3=nearIdxs(ki);
                if ni3==bestParent, continue; end
                rewireCost = bestNewCost + utils.configDistance(qNew,rrtNodes(ni3,:));
                if rewireCost < rrtCosts(ni3)
                    nC3=max(3,ceil(utils.configDistance(qNew,rrtNodes(ni3,:))/0.015));
                    ef3=true;
                    for ci3=1:nC3
                        t4=(ci3-1)/(nC3-1);
                        qC3=qNew+t4*(rrtNodes(ni3,:)-qNew);
                        if fastCollision(qC3, bodySpheresBase, obstacles, utils), ef3=false; break; end
                    end
                    if ef3
                        rrtParents(ni3)=newIdx;
                        rrtCosts(ni3)=rewireCost;
                        totalRewires=totalRewires+1;
                        % FIX B2/E1: Iterative (BFS) cost propagation — avoids recursion stack overflow
                        propagateCostIterative(ni3, globalIter);
                    end
                end
            end

            % Check goal
            if utils.configDistance(qNew,goalCfg)<=goalTol
                pathCost=bestNewCost+utils.configDistance(qNew,goalCfg);
                if pathCost<bestCost
                    bestCost=pathCost;
                    % Extract path by walking parent pointers
                    rrtPath=goalCfg;
                    pidx=newIdx;
                    while pidx>0
                        rrtPath=[rrtNodes(pidx,:);rrtPath]; %#ok<AGROW>
                        pidx=rrtParents(pidx);
                    end
                    costHistory(end+1,:)=[globalIter bestCost]; % FIX B9: use globalIter
                end
            end

            % Progress bar
            progFG.Position(3)=max(0.001,iter/nIter);

            % ── Visualization update via PERSISTENT HANDLES (no renderScene!) ──
            if showTree && mod(iter,vizInterval)==0
                % Build edge data from rrtParents (no separate edge list needed)
                nCur = size(rrtNodes,1);
                validIdx = find(rrtParents(1:nCur) > 0);
                if ~isempty(validIdx)
                    p1 = rrtNodes(rrtParents(validIdx),:);
                    p2 = rrtNodes(validIdx,:);
                    edgeX = reshape([p1(:,1)'; p2(:,1)'; nan(1,numel(validIdx))], [], 1);
                    edgeY = reshape([p1(:,2)'; p2(:,2)'; nan(1,numel(validIdx))], [], 1);
                    edgeZ = reshape([p1(:,3)'; p2(:,3)'; nan(1,numel(validIdx))], [], 1);
                    set(hTree, 'XData', edgeX, 'YData', edgeY, 'ZData', edgeZ);
                end

                % Update path overlay
                if ~isempty(rrtPath)
                    set(hPathViz, 'XData', rrtPath(:,1), 'YData', rrtPath(:,2), 'ZData', rrtPath(:,3));
                end

                % Flash newest node
                set(hNewNode, 'XData', qNew(1), 'YData', qNew(2), 'ZData', qNew(3));

                % Update cost convergence plot (persistent line — no cla)
                if ~isempty(costHistory)
                    set(hCostLine, 'XData', costHistory(:,1), 'YData', costHistory(:,2));
                    title(axCost,sprintf('Cost Convergence  |  Best: %.4f',bestCost),'Color',[0.10 0.20 0.50],'FontSize',10);
                end

                nCur=size(rrtNodes,1);
                statusTxt.String=sprintf('RRT* ... %d nodes | Rewires: %d | Best: %.3f',nCur,totalRewires,bestCost);
                statsTxt.String=sprintf('Nodes: %d  |  Cost: %.4f  |  Rewires: %d',nCur,bestCost,totalRewires);
                drawnow limitrate;
            end
        end

        % FIX B9: Advance global iteration counter
        totalItersDone = totalItersDone + iter;

        % ── Final render ──
        if ~isempty(rrtPath)
            % Use fast local smoother (avoids FK-based utils.smoothPath which freezes
            % on long paths — fastSmoothPath reuses pre-computed bodySpheresBase and
            % the vectorized fastCollision, which is ~100x faster per check point)
            statusTxt.String='Smoothing path...';
            statusTxt.ForegroundColor=ORG;
            drawnow limitrate;
            rrtPath=fastSmoothPath(rrtPath, bodySpheresBase, obstacles, 80);
            statusTxt.String=sprintf('✓ Path: %d pts, cost=%.3f, rewires=%d',size(rrtPath,1),bestCost,totalRewires);
            statusTxt.ForegroundColor=GRN;
        else
            statusTxt.String=sprintf('✕ No path after %d iters',nIter);
            statusTxt.ForegroundColor=RED;
        end
        progFG.Position(3)=1.0;
        statsTxt.String=sprintf('Nodes: %d  |  Cost: %.4f  |  Rewires: %d',size(rrtNodes,1),bestCost,totalRewires);

        % Final clean scene with tree overlay
        renderScene();
        
        % Ensure old tree lines are fully erased to prevent darkening overload
        delete(findobj(axR, 'Tag', 'StaticTree'));
        
        nCur = size(rrtNodes,1);
        if showTree && nCur > 1
            validIdx = find(rrtParents(1:nCur) > 0);
            if ~isempty(validIdx)
                p1 = rrtNodes(rrtParents(validIdx),:);
                p2 = rrtNodes(validIdx,:);
                edgeX = reshape([p1(:,1)'; p2(:,1)'; nan(1,numel(validIdx))], [], 1);
                edgeY = reshape([p1(:,2)'; p2(:,2)'; nan(1,numel(validIdx))], [], 1);
                edgeZ = reshape([p1(:,3)'; p2(:,3)'; nan(1,numel(validIdx))], [], 1);
                plot3(axR,edgeX,edgeY,edgeZ,'-','Color',[CYAN 0.18],'LineWidth',0.4,'Tag','StaticTree');
            end
        end
        if ~isempty(rrtPath)
            plot3(axR,rrtPath(:,1),rrtPath(:,2),rrtPath(:,3),'-','Color',GOLD,'LineWidth',3.5);
            plot3(axR,rrtPath(:,1),rrtPath(:,2),rrtPath(:,3),'o','MarkerSize',4,'MarkerFaceColor',GOLD,'MarkerEdgeColor',[0.4 0.3 0]);
        end

        % Final cost plot
        if ~isempty(costHistory)
            cla(axCost);
            plot(axCost,costHistory(:,1),costHistory(:,2),'-o','Color',GOLD,'LineWidth',2,...
                'MarkerSize',4,'MarkerFaceColor',GOLD);
            xlabel(axCost,'Iteration','Color',DIM); ylabel(axCost,'Best Cost','Color',DIM);
            title(axCost,sprintf('Cost Convergence  |  Best: %.4f',bestCost),'Color',[0.10 0.20 0.50],'FontSize',10);
            set(axCost,'Color',[0.97 0.97 0.98],'XColor',DIM,'YColor',DIM,'GridColor',[0.80 0.82 0.85]);
            grid(axCost,'on');
        end

        drawnow;
        isPlanning=false;
    end

    % FIX B2/E1: Iterative BFS cost propagation — replaces recursive version
    % that could stack-overflow on deep trees.
    function propagateCostIterative(startNode, globIter)
        queue = zeros(1, 1000); % Pre-allocate for O(1) queue shift operations
        qHead = 1; qTail = 1;
        queue(qTail) = startNode; qTail = qTail + 1;
        
        while qHead < qTail
            nodeIdx = queue(qHead);
            qHead = qHead + 1;
            
            % Check if this improved node upgrades the best cost toward goal
            if utils.configDistance(rrtNodes(nodeIdx,:), goalCfg) <= goalTol
                pCost = rrtCosts(nodeIdx) + utils.configDistance(rrtNodes(nodeIdx,:), goalCfg);
                if pCost < bestCost
                    bestCost = pCost;
                    rrtPath = goalCfg;
                    pidx = nodeIdx;
                    while pidx > 0
                        rrtPath = [rrtNodes(pidx,:); rrtPath]; %#ok<AGROW>
                        pidx = rrtParents(pidx);
                    end
                    costHistory(end+1,:) = [globIter bestCost];
                end
            end

            children = find(rrtParents == nodeIdx);
            for ci = 1:numel(children)
                ch = children(ci);
                newCost = rrtCosts(nodeIdx) + utils.configDistance(rrtNodes(nodeIdx,:), rrtNodes(ch,:));
                if newCost < rrtCosts(ch)
                    rrtCosts(ch) = newCost;
                    if qTail > length(queue)
                        queue = [queue, zeros(1, 1000)]; %#ok<AGROW>
                    end
                    queue(qTail) = ch;
                    qTail = qTail + 1;
                end
            end
        end
    end

    % ── FAST PATH SMOOTHER ──────────────────────────────────
    % Random shortcutting using fastCollision (pre-computed spheres, no FK).
    % ~100x faster than utils.smoothPath which calls getTransform 24× per check.
    function smoothed = fastSmoothPath(path, spheresBase, obs, maxIter)
        smoothed = path;
        n = size(smoothed, 1);
        if n <= 2, return; end
        maxSkip = 8;   % max waypoints to jump per shortcut attempt
        nCheck  = 6;   % collision check points along shortcut segment
        for it = 1:maxIter
            n = size(smoothed, 1);
            if n <= 2, break; end
            i = randi(n-2);
            skip = randi(min(maxSkip, n-i));
            j = i + skip + 1;
            if j > n, j = n; end
            % Check the direct shortcut segment for collisions
            free = true;
            for k = 1:nCheck
                t = (k-1) / max(1, nCheck-1);
                qMid = smoothed(i,:) + t*(smoothed(j,:) - smoothed(i,:));
                if fastCollision(qMid, spheresBase, obs, utils)
                    free = false; break;
                end
            end
            if free
                smoothed = [smoothed(1:i,:); smoothed(j:end,:)];
            end
        end
    end

    %% ═══════════════════════════════════════════════════════
    %  ANIMATE WALK
    %  — Path densification: waypoints resampled at fixed spatial step
    %    so robot moves the same distance per frame regardless of how
    %    many waypoints fastSmoothPath left behind.
    %  — Real pause() enforces minimum frame time (no skip-only limiter).
    %  — Children counted by index (not setdiff) to identify new patches.
    %  — Guard against single-point path.
    %% ═══════════════════════════════════════════════════════
    function animateWalkCB(~,~)
        if isempty(rrtPath)
            statusTxt.String='⚠ No path'; statusTxt.ForegroundColor=RED; return;
        end
        if isAnimating, return; end
        if size(rrtPath,1) < 2
            statusTxt.String='⚠ Path too short to animate'; statusTxt.ForegroundColor=RED; return;
        end

        isAnimating=true; stopFlag=false;
        spd = round(animSpeedSld.Value);   % 1 (slow) … 8 (fast)

        % ── STEP 1: Densify path so each frame advances a fixed distance ──
        % denseStep is the config-space distance the robot moves per frame.
        % Smaller = smoother / slower.  Range: 0.008 (spd=1) → 0.036 (spd=8).
        denseStep = 0.006 + (spd-1) * 0.004;
        gaitFreq  = 3.5;
        animPath  = rrtPath(1,:);
        for k = 2:size(rrtPath,1)
            segDist = utils.configDistance(rrtPath(k-1,:), rrtPath(k,:));
            nSeg    = max(2, ceil(segDist / denseStep));
            for m = 1:nSeg
                tm = m / nSeg;
                animPath(end+1,:) = rrtPath(k-1,:) + tm*(rrtPath(k,:)-rrtPath(k-1,:)); %#ok<AGROW>
            end
        end
        totalF = size(animPath,1);

        statusTxt.String='Walking...'; statusTxt.ForegroundColor=[0.15 0.45 0.85];

        % ── STEP 2: Render static environment once, preserve viewport ──
        initXLim=get(axR,'XLim'); initYLim=get(axR,'YLim');
        initZLim=get(axR,'ZLim'); initView=get(axR,'View');
        renderScene();
        set(axR,'XLim',initXLim,'YLim',initYLim,'ZLim',initZLim);
        view(axR,initView(1),initView(2));

        % Draw planned path as reference line
        plot3(axR,rrtPath(:,1),rrtPath(:,2),rrtPath(:,3),'-','Color',[GOLD 0.5],'LineWidth',2);

        % Persistent overlay handles
        hTraversed = plot3(axR, nan,nan,nan, '-', 'Color',[0.10 0.50 0.90], 'LineWidth',3);
        hMarker    = plot3(axR, nan,nan,nan, 'v', 'MarkerSize',10, ...
            'MarkerFaceColor',[0.85 0.15 0.15], 'MarkerEdgeColor','k');

        hRobotGroup = gobjects(1); delete(hRobotGroup);

        targetFrameTime = 1/30;   % 30 fps ceiling

        % ── STEP 3: Single loop over dense frames ──
        for fc = 1:totalF
            if stopFlag, break; end

            cfg   = animPath(fc,:);
            phase = gaitFreq * (fc-1) / max(1, totalF-1);

            tFrameStart = tic;   % start timing BEFORE render work

            % Compute gait angles for this phase
            q_g = utils.generateGaitAngles(phase, q_home);

            % Delete previous robot group
            if isvalid(hRobotGroup), delete(hRobotGroup); end

            % Show robot at origin, then move via hgtransform.
            % Count children BEFORE show() — newest children are at front of array.
            nBefore = numel(axR.Children);
            show(robot, q_g, 'Parent',axR, 'PreservePlot',true, 'Visuals','on', 'Frames','off');
            robotPatches = axR.Children(1 : numel(axR.Children)-nBefore);

            % Apply SE(3) base pose
            T = trvec2tform(cfg(1:3)) * eul2tform(deg2rad(cfg(4:6)), 'ZYX');
            hRobotGroup = hgtransform('Parent',axR, 'Matrix',T);
            if ~isempty(robotPatches)
                set(robotPatches, 'Parent', hRobotGroup);
            end

            % Traversed path indicator (updates every frame, not just per segment)
            set(hTraversed, 'XData',animPath(1:fc,1), ...
                            'YData',animPath(1:fc,2), ...
                            'ZData',animPath(1:fc,3));

            % Position marker
            set(hMarker, 'XData',cfg(1), 'YData',cfg(2), 'ZData',cfg(3)+0.06);

            title(axR,sprintf('RRT* Walk — [%.2f, %.2f, %.2f]',cfg(1),cfg(2),cfg(3)), ...
                'Color',[0.10 0.20 0.50],'FontSize',13);
            progFG.Position(3) = max(0.001, fc/totalF);
            statusTxt.String   = sprintf('Walking... %d / %d frames',fc,totalF);

            drawnow;   % full flush every frame — rate controlled by pause() below

            % ── Enforce frame rate with an actual pause ──
            % This is what was missing: without pause(), the loop flies
            % through all frames in microseconds between renders.
            elapsed = toc(tFrameStart);
            if elapsed < targetFrameTime
                pause(targetFrameTime - elapsed);
            end
        end

        % Cleanup
        if isvalid(hRobotGroup), delete(hRobotGroup); end
        isAnimating=false;
        if ~stopFlag
            statusTxt.String='✓ Walk complete!';
            statusTxt.ForegroundColor=GRN;
            progFG.Position(3)=1;
        end
        renderScene();
    end

    %% ═══════════════════════════════════════════════════════
    %  RENDERING
    %% ═══════════════════════════════════════════════════════
    function renderScene()
        cla(axR);

        % Light ground plane (matching octapod_path_sim.m)
        gS=1.2; gz=-0.33;
        patch(axR,gS*[-1 1 1 -1],gS*[-1 -1 1 1],[gz gz gz gz], ...
            'FaceColor',[0.88 0.90 0.88],'FaceAlpha',0.25,'EdgeColor','none');
        gv=-gS:0.1:gS;
        for g=gv
            plot3(axR,[g g],[-gS gS],[gz gz],'Color',[0.65 0.67 0.63 0.25],'LineWidth',0.3);
            plot3(axR,[-gS gS],[g g],[gz gz],'Color',[0.65 0.67 0.63 0.25],'LineWidth',0.3);
        end

        % World axes
        quiver3(axR,0,0,gz+0.01,0.12,0,0,'Color',[0.85 0.15 0.15],'LineWidth',2,'MaxHeadSize',0.4,'AutoScale','off');
        quiver3(axR,0,0,gz+0.01,0,0.12,0,'Color',[0.15 0.70 0.20],'LineWidth',2,'MaxHeadSize',0.4,'AutoScale','off');
        quiver3(axR,0,0,gz+0.01,0,0,0.12,'Color',[0.15 0.40 0.90],'LineWidth',2,'MaxHeadSize',0.4,'AutoScale','off');

        % Obstacles
        for oi=1:numel(obstacles), drawObstacle(axR,obstacles(oi)); end

        % Dynamic collision checking for ghosts (swept multi-phase spheres)
        sBase = [];
        for ph = 0:0.25:0.75
            q_g = utils.generateGaitAngles(ph, q_home);
            sph = utils.getBodySpheres(robot, q_g);
            sBase = [sBase; sph(2:end,:)];
        end
        sBase = [sph(1,:); sBase];
        
        sCol = fastCollision(startCfg, sBase, obstacles, utils);
        gCol = fastCollision(goalCfg, sBase, obstacles, utils);

        % Start / Goal ghosts
        drawGhost(axR,startCfg,GRN,'START',sBase,sCol);
        drawGhost(axR,goalCfg,RED,'GOAL',sBase,gCol);

        % Path
        if ~isempty(rrtPath)
            plot3(axR,rrtPath(:,1),rrtPath(:,2),rrtPath(:,3),'-','Color',GOLD,'LineWidth',3);
        end

        % Axes styling — WHITE THEME matching octapod_path_sim.m
        axR.Color = [0.95 0.96 0.98];
        grid(axR,'on'); axis(axR,'equal');
        set(axR,'XLim',[-0.50 1.20],'YLim',[-0.70 0.70],'ZLim',[-0.40 0.50]);
        view(axR,150,28);
        xlabel(axR,'X (m)'); ylabel(axR,'Y (m)'); zlabel(axR,'Z (m)');
        axR.GridColor = [0.70 0.72 0.75];
        axR.XColor = [0.30 0.30 0.35];
        axR.YColor = [0.30 0.30 0.35];
        axR.ZColor = [0.30 0.30 0.35];
        camlight(axR,'headlight'); camlight(axR,'left'); lighting(axR,'gouraud');
        title(axR,'RRT* Optimal Path Planning','Color',[0.10 0.20 0.50],'FontSize',13);
        rotate3d(axR,'on');
    end

    function closeFig(~,~), stopFlag=true; pause(0.05); delete(fig); end
end

%% ═══════════════════════════════════════════════════════════════════════
%  HELPERS (local functions)
%% ═══════════════════════════════════════════════════════════════════════
function drawGhost(ax,cfg,clr,label,spheresBase,isColliding)
    plot3(ax,cfg(1),cfg(2),cfg(3),'o','MarkerSize',16,'MarkerFaceColor',clr,'MarkerEdgeColor',clr*0.6,'LineWidth',2);
    text(ax,cfg(1),cfg(2),cfg(3)+0.07,label,'Color',clr,'FontSize',9,'FontWeight','bold','HorizontalAlignment','center');

    % FIX B5: Clamp ghost radius to a reasonable visual bound
    if nargin >= 5 && ~isempty(spheresBase)
        linkDists = sqrt(sum(spheresBase(:,1:3).^2, 2)) + spheresBase(:,4);
        r = min(max(linkDists), 0.25);  % clamp: never larger than 25 cm visual ring
    else
        r = 0.12;
    end
    th=linspace(0,2*pi,40);
    plot3(ax,cfg(1)+r*cos(th),cfg(2)+r*sin(th),repmat(cfg(3),1,40),'-','Color',[clr 0.4],'LineWidth',1.5);

    if nargin >= 6 && isColliding
        T = trvec2tform(cfg(1:3)) * eul2tform(deg2rad(cfg(4:6)), 'ZYX');
        R = T(1:3,1:3); t_vec = T(1:3,4);
        centers = (R * spheresBase(:,1:3)' + t_vec)';
        [X,Y,Z] = sphere(8);
        for s = 1:size(centers,1)
            surf(ax, centers(s,1)+spheresBase(s,4)*X, ...
                     centers(s,2)+spheresBase(s,4)*Y, ...
                     centers(s,3)+spheresBase(s,4)*Z, ...
                 'FaceColor','r','FaceAlpha',0.15,'EdgeColor','none');
        end
    end
end

function drawObstacle(ax,obs)
    switch obs.type
        case 'box'
            c=obs.center; d=obs.params/2;
            V=[c(1)-d(1) c(2)-d(2) c(3)-d(3);c(1)+d(1) c(2)-d(2) c(3)-d(3);c(1)+d(1) c(2)+d(2) c(3)-d(3);c(1)-d(1) c(2)+d(2) c(3)-d(3);
               c(1)-d(1) c(2)-d(2) c(3)+d(3);c(1)+d(1) c(2)-d(2) c(3)+d(3);c(1)+d(1) c(2)+d(2) c(3)+d(3);c(1)-d(1) c(2)+d(2) c(3)+d(3)];
            F=[1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8;1 2 3 4;5 6 7 8];
            patch(ax,'Vertices',V,'Faces',F,'FaceColor',[0.90 0.25 0.18],'FaceAlpha',0.45,'EdgeColor',[0.60 0.15 0.10],'LineWidth',1.2);
        case 'sphere'
            [X,Y,Z]=sphere(20);
            surf(ax,obs.center(1)+obs.params*X,obs.center(2)+obs.params*Y,obs.center(3)+obs.params*Z,...
                'FaceColor',[0.90 0.25 0.18],'FaceAlpha',0.40,'EdgeColor',[0.60 0.15 0.10],'EdgeAlpha',0.15);
        case 'cylinder'
            [X,Y,Z]=cylinder(obs.params(1),24); Z=Z*obs.params(2)-obs.params(2)/2;
            surf(ax,obs.center(1)+X,obs.center(2)+Y,obs.center(3)+Z,...
                'FaceColor',[0.90 0.25 0.18],'FaceAlpha',0.40,'EdgeColor',[0.60 0.15 0.10],'EdgeAlpha',0.15);
    end
end

function h=mkBtn(p,s,pos,bg,cb)
    h=uicontrol(p,'Style','pushbutton','String',s,'Units','normalized','Position',pos,...
        'FontSize',9,'FontWeight','bold','BackgroundColor',bg,'ForegroundColor',[1 1 1],'Callback',cb);
end

function mkHdr(p,s,y,bg,fg)
    uicontrol(p,'Style','text','String',s,'Units','normalized','Position',[0 y 1 0.020],...
        'FontSize',8,'FontWeight','bold','HorizontalAlign','left','BackgroundColor',bg,'ForegroundColor',fg);
end

%% ═══════════════════════════════════════════════════════
%  FAST COLLISION HANDLER for RRT* Acceleration
%% ═══════════════════════════════════════════════════════
function col = fastCollision(cfg, spheresBase, obstacles, utils)
    col = false;
    if isempty(obstacles), return; end
    % FIX B14 (consistent): cfg = [x y z Yaw Pitch Roll] — eul2tform 'ZYX' takes [Z=Yaw, Y=Pitch, X=Roll]
    T = trvec2tform(cfg(1:3)) * eul2tform(deg2rad(cfg(4:6)), 'ZYX');
    R = T(1:3,1:3); t = T(1:3,4);
    centers = (R * spheresBase(:,1:3)' + t)';
    for s = 1:size(centers,1)
        for oi = 1:numel(obstacles)
            if utils.checkSphereObstacle(centers(s,:), spheresBase(s,4), obstacles(oi))
                col = true; return;
            end
        end
    end
end