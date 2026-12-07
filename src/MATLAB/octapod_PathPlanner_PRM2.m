% ═══════════════════════════════════════════════════════════════════════
%  OCTAPOD PATH PLANNER — PRM (Probabilistic Roadmap)
%
%  Interactive GUI with:
%    • Obstacle editor (box, sphere, cylinder)
%    • Start & goal SE(3) configuration
%    • PRM: Build phase (sample + connect) with real-time visualization
%    • Query phase: Dijkstra shortest path on roadmap
%    • Roadmap can be REUSED for multiple start/goal queries
%    • Smooth robot walking animation along the found path
%
%  Requires: Robotics System Toolbox, octapod_utils.m
% ═══════════════════════════════════════════════════════════════════════

function octapod_PathPlanner_PRM()

    utils = octapod_utils();
    robot = utils.buildOctapodRobot();
    q_home = homeConfiguration(robot);

    %% ================= STATE =================
    obstacles = struct('type',{},'center',{},'params',{});
    startCfg = [0 0 0 0 0 0];
    goalCfg  = [0.60 0 0 0 0 0];
    prmNodes = [];  prmAdj = [];  prmPath = [];
    stopFlag = false; isBuilding = false; isAnimating = false;
    roadmapBuilt = false;

    nSamples = 300;
    kNeighbors = 10;
    connRadius = 0.40;

    ws_lo = [-0.30 -0.50 -0.10 -20 -15 -90];
    ws_hi = [ 1.00  0.50  0.20  20  15  90];

    %% ================= COLORS =================
    BG=[0.05 0.07 0.10]; PANEL=[0.07 0.09 0.14]; BG2=[0.10 0.13 0.20]; BG3=[0.11 0.14 0.22];
    ACC=[0.00 0.65 0.55]; GRN=[0.10 0.85 0.50]; RED=[0.95 0.20 0.25]; ORG=[1.00 0.60 0.15];
    PUR=[0.50 0.25 0.80]; TEAL=[0.00 0.75 0.70]; WHT=[0.90 0.92 0.96]; DIM=[0.40 0.45 0.58];
    GOLD=[1.00 0.82 0.20]; CYAN=[0.30 0.85 0.95]; LIME=[0.55 0.95 0.25];

    %% ================= FIGURE =================
    fig = figure('Name','OCTAPOD · PRM Path Planner · SE(3)×R²⁴', ...
        'NumberTitle','off','Color',BG, ...
        'Position',[25 25 1700 920],'CloseRequestFcn',@closeFig, ...
        'MenuBar','none','ToolBar','none');

    % 3D Viewport
    axR = axes('Parent',fig,'Units','normalized','Position',[0.275 0.01 0.72 0.98]);
    hold(axR,'on'); rotate3d(axR,'on');

    %% ================= LEFT PANEL =================
    pnl = uipanel(fig,'Title','','BorderType','none','BackgroundColor',PANEL, ...
        'Units','normalized','Position',[0 0 0.27 1]);

    uicontrol(pnl,'Style','text','String','  ⬡ PRM PATH PLANNER', ...
        'Units','normalized','Position',[0 0.965 1 0.033], ...
        'FontSize',11,'FontWeight','bold','HorizontalAlign','left', ...
        'BackgroundColor',ACC,'ForegroundColor',WHT);
    uicontrol(pnl,'Style','text','String','  Probabilistic Roadmap  ·  Multi-Query  ·  SE(3)', ...
        'Units','normalized','Position',[0 0.945 1 0.018], ...
        'FontSize',7,'FontWeight','bold','HorizontalAlign','left', ...
        'BackgroundColor',[0.04 0.12 0.10],'ForegroundColor',ACC);

    % ── OBSTACLE EDITOR ──
    mkHdr(pnl,'  OBSTACLE EDITOR',0.920,[0.15 0.10 0.06],ORG);
    obsTypeStr={'Box','Sphere','Cylinder'};
    uicontrol(pnl,'Style','text','String','Type:','Units','normalized','Position',[0.03 0.894 0.14 0.020],'FontSize',8,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsTypePop=uicontrol(pnl,'Style','popupmenu','String',obsTypeStr,'Units','normalized','Position',[0.18 0.892 0.35 0.026],'FontSize',8);
    uicontrol(pnl,'Style','text','String','Pos X','Units','normalized','Position',[0.03 0.866 0.12 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsXEdit=uicontrol(pnl,'Style','edit','String','0.35','Units','normalized','Position',[0.16 0.864 0.13 0.024],'FontSize',8);
    uicontrol(pnl,'Style','text','String','Y','Units','normalized','Position',[0.31 0.866 0.05 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsYEdit=uicontrol(pnl,'Style','edit','String','0.00','Units','normalized','Position',[0.37 0.864 0.13 0.024],'FontSize',8);
    uicontrol(pnl,'Style','text','String','Z','Units','normalized','Position',[0.52 0.866 0.05 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsZEdit=uicontrol(pnl,'Style','edit','String','0.00','Units','normalized','Position',[0.58 0.864 0.13 0.024],'FontSize',8);
    uicontrol(pnl,'Style','text','String','Size','Units','normalized','Position',[0.03 0.838 0.10 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    obsSxEdit=uicontrol(pnl,'Style','edit','String','0.10','Units','normalized','Position',[0.03 0.814 0.13 0.024],'FontSize',8);
    obsSyEdit=uicontrol(pnl,'Style','edit','String','0.25','Units','normalized','Position',[0.18 0.814 0.13 0.024],'FontSize',8);
    obsSzEdit=uicontrol(pnl,'Style','edit','String','0.30','Units','normalized','Position',[0.33 0.814 0.13 0.024],'FontSize',8);
    mkBtn(pnl,'+ Add',[0.50 0.814 0.23 0.028],ORG,@addObstacleCB);
    mkBtn(pnl,'✕ Clear',[0.75 0.814 0.22 0.028],RED,@clearObstaclesCB);
    obsListBox=uicontrol(pnl,'Style','listbox','String',{},'Units','normalized','Position',[0.03 0.752 0.70 0.054],'FontSize',7,'BackgroundColor',BG2,'ForegroundColor',WHT);
    mkBtn(pnl,'Del',[0.76 0.770 0.20 0.028],[0.60 0.15 0.15],@deleteObstacleCB);

    % ── START / GOAL ──
    mkHdr(pnl,'  START & GOAL',0.728,[0.04 0.14 0.08],GRN);
    labels={'X','Y','Z','Roll','Pitch','Yaw'};
    sLo=[-0.30 -0.50 -0.10 -30 -20 -180]; sHi=[1.00 0.50 0.20 30 20 180];
    startSld=gobjects(6,1); goalSld=gobjects(6,1);
    startValH=gobjects(6,1); goalValH=gobjects(6,1);
    sH=0.024;
    for i=1:6
        yP=0.726-i*sH;
        uicontrol(pnl,'Style','text','String',labels{i},'Units','normalized','Position',[0.03 yP+0.002 0.10 0.016],'FontSize',6,'BackgroundColor',PANEL,'ForegroundColor',DIM);
        startSld(i)=uicontrol(pnl,'Style','slider','Min',sLo(i),'Max',sHi(i),'Value',startCfg(i),'Units','normalized','Position',[0.14 yP+0.004 0.18 0.014],'Tag',sprintf('s%d',i),'Callback',@startSldCB,'BackgroundColor',GRN);
        startValH(i)=uicontrol(pnl,'Style','text','String',sprintf('%.2f',startCfg(i)),'Units','normalized','Position',[0.33 yP 0.12 0.018],'FontSize',6,'BackgroundColor',PANEL,'ForegroundColor',GRN);
        goalSld(i)=uicontrol(pnl,'Style','slider','Min',sLo(i),'Max',sHi(i),'Value',goalCfg(i),'Units','normalized','Position',[0.51 yP+0.004 0.18 0.014],'Tag',sprintf('g%d',i),'Callback',@goalSldCB,'BackgroundColor',RED);
        goalValH(i)=uicontrol(pnl,'Style','text','String',sprintf('%.2f',goalCfg(i)),'Units','normalized','Position',[0.70 yP 0.12 0.018],'FontSize',6,'BackgroundColor',PANEL,'ForegroundColor',RED);
    end

    % ── PRM PARAMETERS ──
    yBase=0.726-6*sH-0.016;
    mkHdr(pnl,'  PRM PARAMETERS',yBase,[0.06 0.04 0.14],TEAL);

    pY=yBase-0.028;
    uicontrol(pnl,'Style','text','String','N Samples','Units','normalized','Position',[0.03 pY 0.20 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    nSampSld=uicontrol(pnl,'Style','slider','Min',50,'Max',2000,'Value',nSamples,'Units','normalized','Position',[0.24 pY+0.002 0.40 0.014],'BackgroundColor',TEAL);
    nSampTxt=uicontrol(pnl,'Style','text','String',sprintf('%d',nSamples),'Units','normalized','Position',[0.66 pY 0.30 0.018],'FontSize',7,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',GOLD);
    set(nSampSld,'Callback',@(s,~)set(nSampTxt,'String',sprintf('%d',round(s.Value))));

    pY=pY-0.026;
    uicontrol(pnl,'Style','text','String','K Neighbors','Units','normalized','Position',[0.03 pY 0.20 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    kNeighSld=uicontrol(pnl,'Style','slider','Min',3,'Max',20,'Value',kNeighbors,'Units','normalized','Position',[0.24 pY+0.002 0.40 0.014],'BackgroundColor',TEAL);
    kNeighTxt=uicontrol(pnl,'Style','text','String',sprintf('%d',kNeighbors),'Units','normalized','Position',[0.66 pY 0.30 0.018],'FontSize',7,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',GOLD);
    set(kNeighSld,'Callback',@(s,~)set(kNeighTxt,'String',sprintf('%d',round(s.Value))));

    pY=pY-0.026;
    uicontrol(pnl,'Style','text','String','Conn Radius','Units','normalized','Position',[0.03 pY 0.20 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    connRSld=uicontrol(pnl,'Style','slider','Min',0.05,'Max',0.60,'Value',connRadius,'Units','normalized','Position',[0.24 pY+0.002 0.40 0.014],'BackgroundColor',TEAL);
    connRTxt=uicontrol(pnl,'Style','text','String',sprintf('%.3f',connRadius),'Units','normalized','Position',[0.66 pY 0.30 0.018],'FontSize',7,'FontWeight','bold','BackgroundColor',PANEL,'ForegroundColor',GOLD);
    set(connRSld,'Callback',@(s,~)set(connRTxt,'String',sprintf('%.3f',s.Value)));

    pY=pY-0.024;
    showRoadmapChk=uicontrol(pnl,'Style','checkbox','String',' Show roadmap nodes & edges','Value',1,'Units','normalized','Position',[0.03 pY 0.92 0.022],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',CYAN);

    % ── ACTION BUTTONS ──
    pY=pY-0.038;
    mkBtn(pnl,'⬡  BUILD ROADMAP',[0.03 pY 0.60 0.034],TEAL,@buildRoadmapCB);
    mkBtn(pnl,'■  STOP',[0.66 pY 0.30 0.034],RED,@(~,~)doStop());
    pY=pY-0.036;
    mkBtn(pnl,'🔍  QUERY PATH (Dijkstra)',[0.03 pY 0.60 0.034],GRN,@queryPathCB);
    mkBtn(pnl,'↻  RESET',[0.66 pY 0.30 0.034],[0.40 0.42 0.50],@resetCB);
    pY=pY-0.036;
    mkBtn(pnl,'▶  ANIMATE WALK',[0.03 pY 0.92 0.034],[0.15 0.45 0.85],@animateWalkCB);
    pY=pY-0.026;
    uicontrol(pnl,'Style','text','String','Anim Speed','Units','normalized','Position',[0.03 pY 0.20 0.018],'FontSize',7,'BackgroundColor',PANEL,'ForegroundColor',DIM);
    animSpeedSld=uicontrol(pnl,'Style','slider','Min',1,'Max',8,'Value',3,'Units','normalized','Position',[0.24 pY+0.002 0.50 0.014],'BackgroundColor',[0.15 0.45 0.85]);

    % ── STATUS ──
    pY=pY-0.034;
    statusTxt=uicontrol(pnl,'Style','text','String','Ready — Build roadmap, then query path','Units','normalized','Position',[0.02 pY 0.96 0.026],'FontSize',7,'HorizontalAlign','left','BackgroundColor',BG3,'ForegroundColor',GRN);
    progBG=uipanel(pnl,'BorderType','none','BackgroundColor',[0.15 0.18 0.28],'Units','normalized','Position',[0.02 pY-0.010 0.96 0.008]);
    progFG=uipanel(progBG,'BorderType','none','BackgroundColor',ACC,'Units','normalized','Position',[0 0 0.001 1]);

    pY=pY-0.048;
    statsTxt=uicontrol(pnl,'Style','text','String','Roadmap: —  |  Edges: —  |  Path: —','Units','normalized','Position',[0.02 pY 0.96 0.032],'FontSize',7,'HorizontalAlign','left','BackgroundColor',BG2,'ForegroundColor',WHT);

    uicontrol(pnl,'Style','text','String','C = SE(3) × R²⁴  ·  dim = 30  ·  PRM','Units','normalized','Position',[0 0 1 0.016],'FontSize',7,'BackgroundColor',[0.04 0.12 0.10],'ForegroundColor',ACC);

    renderScene();

    %% ═══════════════════════════════════════════════════════
    %  CALLBACKS
    %% ═══════════════════════════════════════════════════════
    function addObstacleCB(~,~)
        types={'box','sphere','cylinder'}; tp=types{obsTypePop.Value};
        cx=str2double(obsXEdit.String); cy=str2double(obsYEdit.String); cz=str2double(obsZEdit.String);
        sx=str2double(obsSxEdit.String); sy=str2double(obsSyEdit.String); sz2=str2double(obsSzEdit.String);
        if any(isnan([cx cy cz sx])), statusTxt.String='⚠ Invalid'; statusTxt.ForegroundColor=RED; return; end
        obs.type=tp; obs.center=[cx cy cz];
        switch tp, case 'box', obs.params=[sx sy sz2]; case 'sphere', obs.params=sx; case 'cylinder', obs.params=[sx sy]; end
        obstacles(end+1)=obs; updateObsList(); roadmapBuilt=false; renderScene();
        statusTxt.String=sprintf('✓ Added %s — rebuild roadmap',tp); statusTxt.ForegroundColor=ORG;
    end
    function deleteObstacleCB(~,~)
        idx=obsListBox.Value;
        if idx>0&&idx<=numel(obstacles), obstacles(idx)=[]; updateObsList(); roadmapBuilt=false; renderScene(); end
    end
    function clearObstaclesCB(~,~)
        obstacles=struct('type',{},'center',{},'params',{}); updateObsList();
        prmNodes=[]; prmAdj=[]; prmPath=[]; roadmapBuilt=false;
        renderScene(); statusTxt.String='Cleared'; statusTxt.ForegroundColor=DIM;
    end
    function updateObsList()
        strs=cell(numel(obstacles),1);
        for k2=1:numel(obstacles), o=obstacles(k2); strs{k2}=sprintf('#%d %s @[%.2f,%.2f,%.2f]',k2,o.type,o.center); end
        obsListBox.String=strs; obsListBox.Value=min(obsListBox.Value,max(1,numel(strs)));
    end
    function startSldCB(src,~), i=str2double(src.Tag(2)); startCfg(i)=src.Value; startValH(i).String=sprintf('%.2f',src.Value); renderScene(); end
    function goalSldCB(src,~), i=str2double(src.Tag(2)); goalCfg(i)=src.Value; goalValH(i).String=sprintf('%.2f',src.Value); renderScene(); end
    function doStop(), stopFlag=true; statusTxt.String='■ Stopped'; statusTxt.ForegroundColor=RED; end
    function resetCB(~,~)
        stopFlag=true; prmNodes=[]; prmAdj=[]; prmPath=[]; roadmapBuilt=false;
        progFG.Position(3)=0.001; statsTxt.String='Roadmap: —  |  Edges: —  |  Path: —';
        statusTxt.String='Reset'; statusTxt.ForegroundColor=DIM; renderScene();
    end

    %% ═══════════════════════════════════════════════════════
    %  BUILD PRM ROADMAP — with real-time visualization
    %% ═══════════════════════════════════════════════════════
    function buildRoadmapCB(~,~)
        if isBuilding, return; end
        isBuilding=true; stopFlag=false;
        nSamples=round(nSampSld.Value);
        kNeighbors=round(kNeighSld.Value);
        connRadius=connRSld.Value;
        showRM=showRoadmapChk.Value;
        q_gait=utils.generateGaitAngles(0,q_home);

        statusTxt.String='Building roadmap — sampling...';
        statusTxt.ForegroundColor=ORG; progFG.Position(3)=0.001; drawnow;

        % Phase 1: Sample collision-free configs
        prmNodes=zeros(0,6);
        vizInterval=max(1,floor(nSamples/100));
        attempts=0; maxAttempts=nSamples*10;

        while size(prmNodes,1)<nSamples && attempts<maxAttempts && ~stopFlag
            attempts=attempts+1;
            qSamp=utils.sampleRandomConfig(ws_lo,ws_hi);
            if ~utils.checkRobotCollision(robot,qSamp,q_gait,obstacles)
                prmNodes(end+1,:)=qSamp; %#ok<AGROW>
            end

            nCurrent=size(prmNodes,1);
            progFG.Position(3)=max(0.001,nCurrent/(nSamples*2)); % first half for sampling

            if showRM && mod(nCurrent,vizInterval)==0 && nCurrent>0
                renderScene();
                scatter3(axR,prmNodes(:,1),prmNodes(:,2),prmNodes(:,3),20,...
                    repmat(CYAN,nCurrent,1),'filled','MarkerFaceAlpha',0.6);
                statusTxt.String=sprintf('Sampling... %d/%d nodes',nCurrent,nSamples);
                drawnow limitrate;
            end
        end

        nN=size(prmNodes,1);
        if nN<2
            statusTxt.String='⚠ Could not sample enough free configs';
            statusTxt.ForegroundColor=RED; isBuilding=false; return;
        end

        % Phase 2: Connect k-nearest neighbors
        statusTxt.String='Connecting neighbors...'; drawnow;
        prmAdj=sparse(nN,nN);
        nEdges=0;
        connVizInterval=max(1,floor(nN/50));

        for ni=1:nN
            if stopFlag, break; end
            % Compute distances to all other nodes
            dists=zeros(nN,1);
            for nj=1:nN
                dists(nj)=utils.configDistance(prmNodes(ni,:),prmNodes(nj,:));
            end
            dists(ni)=inf; % exclude self

            % Find k nearest within connection radius
            [sortedD,sortedIdx]=sort(dists);
            for ki=1:min(kNeighbors,nN-1)
                nj2=sortedIdx(ki);
                if sortedD(ki)>connRadius, break; end
                if prmAdj(ni,nj2)>0, continue; end % already connected

                % Check edge collision
                nCheck=max(3,ceil(sortedD(ki)/0.015));
                edgeFree=true;
                for ci=1:nCheck
                    t2=(ci-1)/(nCheck-1);
                    qC=prmNodes(ni,:)+t2*(prmNodes(nj2,:)-prmNodes(ni,:));
                    if utils.checkRobotCollision(robot,qC,q_gait,obstacles)
                        edgeFree=false; break;
                    end
                end
                if edgeFree
                    prmAdj(ni,nj2)=sortedD(ki);
                    prmAdj(nj2,ni)=sortedD(ki);
                    nEdges=nEdges+1;
                end
            end

            progFG.Position(3)=max(0.001,0.5+0.5*ni/nN);

            if showRM && mod(ni,connVizInterval)==0
                renderScene();
                % Draw all current nodes
                scatter3(axR,prmNodes(:,1),prmNodes(:,2),prmNodes(:,3),18,...
                    repmat(CYAN,nN,1),'filled','MarkerFaceAlpha',0.5);
                % Draw edges
                [ei2,ej2,~]=find(triu(prmAdj));
                edgeX=[]; edgeY=[]; edgeZ=[];
                for ek=1:numel(ei2)
                    p1=prmNodes(ei2(ek),:); p2=prmNodes(ej2(ek),:);
                    edgeX=[edgeX p1(1) p2(1) NaN]; edgeY=[edgeY p1(2) p2(2) NaN]; edgeZ=[edgeZ p1(3) p2(3) NaN];
                end
                if ~isempty(edgeX)
                    plot3(axR,edgeX,edgeY,edgeZ,'-','Color',[TEAL 0.25],'LineWidth',0.5);
                end
                statusTxt.String=sprintf('Connecting... node %d/%d | %d edges',ni,nN,nEdges);
                drawnow limitrate;
            end
        end

        roadmapBuilt=true;
        [ei2,ej2,~]=find(triu(prmAdj));
        statusTxt.String=sprintf('✓ Roadmap built! %d nodes, %d edges',nN,numel(ei2));
        statusTxt.ForegroundColor=GRN;
        statsTxt.String=sprintf('Roadmap: %d nodes  |  Edges: %d  |  Path: —',nN,numel(ei2));
        progFG.Position(3)=1.0;
        renderScene();
        drawRoadmap();
        drawnow;
        isBuilding=false;
    end

    %% ═══════════════════════════════════════════════════════
    %  QUERY PATH — Dijkstra on roadmap
    %% ═══════════════════════════════════════════════════════
    function queryPathCB(~,~)
        if ~roadmapBuilt
            statusTxt.String='⚠ Build roadmap first!'; statusTxt.ForegroundColor=RED; return;
        end
        prmPath=[];
        q_gait=utils.generateGaitAngles(0,q_home);
        nN=size(prmNodes,1);

        % Build an extended adjacency matrix with two extra nodes:
        %   node nN+1 = start,  node nN+2 = goal
        extAdj = [prmAdj, sparse(nN,2); sparse(2,nN+2)];
        startVirtual = nN+1;
        goalVirtual  = nN+2;

        % Connect start virtual node to roadmap
        statusTxt.String='Connecting start to roadmap...'; drawnow;
        startConnected = false;
        dists=zeros(nN,1);
        for ni=1:nN, dists(ni)=utils.configDistance(startCfg,prmNodes(ni,:)); end
        [sortedD,sortedIdx]=sort(dists);
        for ki=1:min(15,nN)
            candidate=sortedIdx(ki);
            nCheck=max(3,ceil(sortedD(ki)/0.015));
            edgeFree=true;
            for ci=1:nCheck
                t2=(ci-1)/(nCheck-1);
                qC=startCfg+t2*(prmNodes(candidate,:)-startCfg);
                if utils.checkRobotCollision(robot,qC,q_gait,obstacles), edgeFree=false; break; end
            end
            if edgeFree
                d=sortedD(ki);
                extAdj(startVirtual,candidate)=d;
                extAdj(candidate,startVirtual)=d;
                startConnected=true;
            end
        end
        if ~startConnected
            statusTxt.String='⚠ Cannot connect start to roadmap — try more samples or move start'; statusTxt.ForegroundColor=RED; return;
        end

        % Connect goal virtual node to roadmap
        statusTxt.String='Connecting goal to roadmap...'; drawnow;
        goalConnected = false;
        dists=zeros(nN,1);
        for ni=1:nN, dists(ni)=utils.configDistance(goalCfg,prmNodes(ni,:)); end
        [sortedD,sortedIdx]=sort(dists);
        for ki=1:min(15,nN)
            candidate=sortedIdx(ki);
            nCheck=max(3,ceil(sortedD(ki)/0.015));
            edgeFree=true;
            for ci=1:nCheck
                t2=(ci-1)/(nCheck-1);
                qC=goalCfg+t2*(prmNodes(candidate,:)-goalCfg);
                if utils.checkRobotCollision(robot,qC,q_gait,obstacles), edgeFree=false; break; end
            end
            if edgeFree
                d=sortedD(ki);
                extAdj(goalVirtual,candidate)=d;
                extAdj(candidate,goalVirtual)=d;
                goalConnected=true;
            end
        end
        if ~goalConnected
            statusTxt.String='⚠ Cannot connect goal to roadmap — try more samples or move goal'; statusTxt.ForegroundColor=RED; return;
        end

        % Dijkstra shortest path on extended graph
        statusTxt.String='Running Dijkstra...'; statusTxt.ForegroundColor=ORG; drawnow;
        [pathIndices, pathCost] = dijkstra(extAdj, startVirtual, goalVirtual);

        if isempty(pathIndices)
            statusTxt.String='✕ No path found — try more samples or larger connection radius';
            statusTxt.ForegroundColor=RED;
            renderScene(); drawRoadmap(); drawnow; return;
        end

        % pathIndices includes startVirtual and goalVirtual; strip them and
        % map inner indices back to prmNodes
        innerIdx = pathIndices(2:end-1);  % roadmap nodes between start and goal
        if isempty(innerIdx)
            prmPath = [startCfg; goalCfg];
        else
            prmPath = [startCfg; prmNodes(innerIdx,:); goalCfg];
        end

        % Smooth
        prmPath=utils.smoothPath(prmPath,robot,q_home,obstacles,60);
        pLen=0; for pi2=2:size(prmPath,1), pLen=pLen+utils.configDistance(prmPath(pi2,:),prmPath(pi2-1,:)); end

        statusTxt.String=sprintf('✓ Path found! %d waypoints, cost=%.3f',size(prmPath,1),pathCost);
        statusTxt.ForegroundColor=GRN;
        statsTxt.String=sprintf('Roadmap: %d nodes  |  Path: %d pts  |  Cost: %.3f',nN,size(prmPath,1),pathCost);

        renderScene(); drawRoadmap();
        % Draw path
        plot3(axR,prmPath(:,1),prmPath(:,2),prmPath(:,3),'-','Color',GOLD,'LineWidth',3.5);
        plot3(axR,prmPath(:,1),prmPath(:,2),prmPath(:,3),'o','MarkerSize',5,'MarkerFaceColor',GOLD,'MarkerEdgeColor',[0.3 0.2 0]);

        % Highlight roadmap path nodes
        for pi3=1:numel(innerIdx)
            ni4=innerIdx(pi3);
            plot3(axR,prmNodes(ni4,1),prmNodes(ni4,2),prmNodes(ni4,3),'s','MarkerSize',10,...
                'MarkerFaceColor',LIME,'MarkerEdgeColor',[0.2 0.3 0.05],'LineWidth',1.5);
        end
        drawnow;
    end

    %% ═══════════════════════════════════════════════════════
    %  DIJKSTRA
    %% ═══════════════════════════════════════════════════════
    function [path, totalCost] = dijkstra(adj, src, dst)
        nN2=size(adj,1);
        dist2=inf(nN2,1); prev=zeros(nN2,1); visited=false(nN2,1);
        dist2(src)=0;

        for iter2=1:nN2
            % Find unvisited with min dist
            tempD=dist2; tempD(visited)=inf;
            [minD,u]=min(tempD);
            if isinf(minD), break; end
            if u==dst, break; end
            visited(u)=true;

            % Relax neighbors
            neighbors=find(adj(u,:)>0);
            for ni=1:numel(neighbors)
                v=neighbors(ni);
                if visited(v), continue; end
                alt=dist2(u)+adj(u,v);
                if alt<dist2(v)
                    dist2(v)=alt; prev(v)=u;
                end
            end
        end

        if isinf(dist2(dst))
            path=[]; totalCost=inf; return;
        end

        % Backtrace
        path=[]; cur=dst; maxSteps=nN2+5;
        while cur~=0 && maxSteps>0
            path=[cur;path]; %#ok<AGROW>
            cur=prev(cur);
            maxSteps=maxSteps-1;
        end
        totalCost=dist2(dst);
    end

    %% ═══════════════════════════════════════════════════════
    %  ANIMATE WALK
    %% ═══════════════════════════════════════════════════════
    function animateWalkCB(~,~)
        if isempty(prmPath), statusTxt.String='⚠ No path'; statusTxt.ForegroundColor=RED; return; end
        if isAnimating, return; end
        isAnimating=true; stopFlag=false;
        nW=size(prmPath,1); spd=round(animSpeedSld.Value);
        interpN=max(5,20-spd*2); gaitFreq=3.0;
        totalF=(nW-1)*interpN; fc=0;
        statusTxt.String='Walking...'; statusTxt.ForegroundColor=[0.15 0.45 0.85];
        for seg=1:nW-1
            if stopFlag, break; end
            c1=prmPath(seg,:); c2=prmPath(seg+1,:);
            for f=1:interpN
                if stopFlag, break; end
                t5=(f-1)/(interpN-1); cfg=c1+t5*(c2-c1);
                fc=fc+1; phase=gaitFreq*fc/totalF;
                q_g=utils.generateGaitAngles(phase,q_home);
                renderRobotAtConfig(cfg,q_g);
                progFG.Position(3)=max(0.001,fc/totalF);
                drawnow limitrate; pause(0.02);
            end
        end
        isAnimating=false;
        if ~stopFlag, statusTxt.String='✓ Walk complete!'; statusTxt.ForegroundColor=GRN; progFG.Position(3)=1; end
    end

    %% ═══════════════════════════════════════════════════════
    %  RENDERING
    %% ═══════════════════════════════════════════════════════
    function renderScene()
        cla(axR);
        gS=1.2; gz=-0.33;
        patch(axR,gS*[-1 1 1 -1],gS*[-1 -1 1 1],[gz gz gz gz],'FaceColor',[0.06 0.08 0.12],'FaceAlpha',0.9,'EdgeColor','none');
        gv=-gS:0.1:gS;
        for g=gv
            plot3(axR,[g g],[-gS gS],[gz gz],'Color',[0.12 0.15 0.22 0.5],'LineWidth',0.4);
            plot3(axR,[-gS gS],[g g],[gz gz],'Color',[0.12 0.15 0.22 0.5],'LineWidth',0.4);
        end
        quiver3(axR,0,0,gz+0.01,0.12,0,0,'Color',[0.90 0.15 0.15],'LineWidth',2,'MaxHeadSize',0.4,'AutoScale','off');
        quiver3(axR,0,0,gz+0.01,0,0.12,0,'Color',[0.15 0.80 0.20],'LineWidth',2,'MaxHeadSize',0.4,'AutoScale','off');
        quiver3(axR,0,0,gz+0.01,0,0,0.12,'Color',[0.15 0.40 0.95],'LineWidth',2,'MaxHeadSize',0.4,'AutoScale','off');
        for oi=1:numel(obstacles), drawObstacle(axR,obstacles(oi)); end
        drawGhost(axR,startCfg,GRN,'START');
        drawGhost(axR,goalCfg,RED,'GOAL');
        if ~isempty(prmPath)
            plot3(axR,prmPath(:,1),prmPath(:,2),prmPath(:,3),'-','Color',GOLD,'LineWidth',3);
        end
        set(axR,'Color',[0.04 0.05 0.08],'GridColor',[0.15 0.18 0.25],'GridAlpha',0.5,...
            'XColor',[0.30 0.35 0.50],'YColor',[0.30 0.35 0.50],'ZColor',[0.30 0.35 0.50]);
        grid(axR,'on'); axis(axR,'equal');
        set(axR,'XLim',[-0.50 1.20],'YLim',[-0.70 0.70],'ZLim',[-0.40 0.50]);
        view(axR,145,25); xlabel(axR,'X'); ylabel(axR,'Y'); zlabel(axR,'Z');
        camlight(axR,'headlight'); camlight(axR,'left'); lighting(axR,'gouraud');
        title(axR,'PRM Roadmap Path Planning','Color',WHT,'FontSize',12);
        rotate3d(axR,'on'); drawnow;
    end

    function drawRoadmap()
        if ~roadmapBuilt||~showRoadmapChk.Value, return; end
        nN2=size(prmNodes,1);
        scatter3(axR,prmNodes(:,1),prmNodes(:,2),prmNodes(:,3),15,...
            repmat(CYAN,nN2,1),'filled','MarkerFaceAlpha',0.45);
        [ei3,ej3,~]=find(triu(prmAdj));
        edgeX=[]; edgeY=[]; edgeZ=[];
        for ek=1:numel(ei3)
            p1=prmNodes(ei3(ek),:); p2=prmNodes(ej3(ek),:);
            edgeX=[edgeX p1(1) p2(1) NaN]; edgeY=[edgeY p1(2) p2(2) NaN]; edgeZ=[edgeZ p1(3) p2(3) NaN];
        end
        if ~isempty(edgeX)
            plot3(axR,edgeX,edgeY,edgeZ,'-','Color',[TEAL 0.20],'LineWidth',0.4);
        end
    end

    function renderRobotAtConfig(cfg,q_gait)
        cla(axR);
        gS=1.2; gz=-0.33;
        patch(axR,gS*[-1 1 1 -1],gS*[-1 -1 1 1],[gz gz gz gz],'FaceColor',[0.06 0.08 0.12],'FaceAlpha',0.9,'EdgeColor','none');
        for oi=1:numel(obstacles), drawObstacle(axR,obstacles(oi)); end
        if ~isempty(prmPath), plot3(axR,prmPath(:,1),prmPath(:,2),prmPath(:,3),'-','Color',[GOLD 0.5],'LineWidth',2); end
        show(robot,q_gait,'Parent',axR,'PreservePlot',false,'Visuals','on','Frames','off');
        T2=trvec2tform(cfg(1:3))*eul2tform(deg2rad(cfg(4:6)),'ZYX');
        hg=hgtransform('Parent',axR,'Matrix',T2);
        ch3=axR.Children; set(ch3(ch3~=hg),'Parent',hg);
        plot3(axR,cfg(1),cfg(2),cfg(3)+0.06,'v','MarkerSize',10,'MarkerFaceColor',GOLD,'MarkerEdgeColor','k');
        set(axR,'Color',[0.04 0.05 0.08],'GridColor',[0.15 0.18 0.25]);
        grid(axR,'on'); axis(axR,'equal');
        cx=cfg(1); cy=cfg(2);
        set(axR,'XLim',[cx-0.40 cx+0.40],'YLim',[cy-0.40 cy+0.40],'ZLim',[-0.40 0.35]);
        view(axR,145,28); camlight(axR,'headlight'); camlight(axR,'left'); lighting(axR,'gouraud');
        title(axR,sprintf('PRM Walk — [%.2f,%.2f,%.2f]',cfg(1:3)),'Color',WHT,'FontSize',11);
        rotate3d(axR,'on');
    end

    function closeFig(~,~), stopFlag=true; pause(0.05); delete(fig); end
end

%% ═══════════════════════════════════════════════════════════════════════
%  HELPERS
%% ═══════════════════════════════════════════════════════════════════════
function drawGhost(ax,cfg,clr,label)
    plot3(ax,cfg(1),cfg(2),cfg(3),'o','MarkerSize',16,'MarkerFaceColor',clr,'MarkerEdgeColor',clr*0.6,'LineWidth',2);
    text(ax,cfg(1),cfg(2),cfg(3)+0.07,label,'Color',clr,'FontSize',9,'FontWeight','bold','HorizontalAlignment','center');
    th=linspace(0,2*pi,30); r=0.10;
    plot3(ax,cfg(1)+r*cos(th),cfg(2)+r*sin(th),repmat(cfg(3),1,30),'-','Color',[clr 0.4],'LineWidth',1.5);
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
