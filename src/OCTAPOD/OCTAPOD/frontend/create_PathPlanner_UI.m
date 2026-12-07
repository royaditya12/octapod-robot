function ui = create_PathPlanner_UI(callbacks, startCfg, goalCfg, stepSize, maxIter, goalBias, rewireR)
    % create_PathPlanner_UI - Builds the interface for octapod_PathPlanner_RRTstar
    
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
        'Position',[25 25 1700 920],'CloseRequestFcn',callbacks.closeFig, ...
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

    mkBtn(pnl,'+ Add',[0.50 0.814 0.23 0.028],ORG,callbacks.addObstacleCB);
    mkBtn(pnl,'✕ Clear',[0.75 0.814 0.22 0.028],RED,callbacks.clearObstaclesCB);

    obsListBox = uicontrol(pnl,'Style','listbox','String',{}, ...
        'Units','normalized','Position',[0.03 0.752 0.70 0.054],'FontSize',7, ...
        'BackgroundColor',BG2,'ForegroundColor',TXT);
    mkBtn(pnl,'Del',[0.76 0.770 0.20 0.028],[0.70 0.20 0.20],callbacks.deleteObstacleCB);

    % ── START / GOAL ──
    mkHdr(pnl,'  START & GOAL',0.728,[0.88 0.94 0.90],GRN);
    labels = {'X','Y','Z','Yaw','Pitch','Roll'};  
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
            'Tag',sprintf('s%d',i),'Callback',callbacks.startSldCB,'BackgroundColor',GRN);
        startValH(i)=uicontrol(pnl,'Style','text','String',sprintf('%.2f',startCfg(i)), ...
            'Units','normalized','Position',[0.33 yP 0.12 0.018], ...
            'FontSize',6,'BackgroundColor',PANEL,'ForegroundColor',GRN);
        goalSld(i)=uicontrol(pnl,'Style','slider','Min',sLo(i),'Max',sHi(i),'Value',goalCfg(i), ...
            'Units','normalized','Position',[0.51 yP+0.004 0.18 0.014], ...
            'Tag',sprintf('g%d',i),'Callback',callbacks.goalSldCB,'BackgroundColor',RED);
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
    mkBtn(pnl,'▶  PLAN (RRT*)',[0.03 pY 0.44 0.034],GRN,callbacks.planPathCB);
    mkBtn(pnl,'■  STOP',[0.50 pY 0.46 0.034],RED,callbacks.doStop);
    pY=pY-0.036;
    mkBtn(pnl,'⟳  Continue Optimizing',[0.03 pY 0.57 0.034],PUR,callbacks.continueCB);
    mkBtn(pnl,'↻  RESET',[0.63 pY 0.33 0.034],[0.50 0.52 0.58],callbacks.resetCB);
    pY=pY-0.036;
    mkBtn(pnl,'▶  ANIMATE WALK',[0.03 pY 0.92 0.034],[0.15 0.45 0.85],callbacks.animateWalkCB);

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

    ui = struct();
    ui.fig = fig;
    ui.axR = axR;
    ui.axCost = axCost;
    ui.pnl = pnl;
    ui.obsTypePop = obsTypePop;
    ui.obsXEdit = obsXEdit;
    ui.obsYEdit = obsYEdit;
    ui.obsZEdit = obsZEdit;
    ui.obsSxEdit = obsSxEdit;
    ui.obsSyEdit = obsSyEdit;
    ui.obsSzEdit = obsSzEdit;
    ui.obsListBox = obsListBox;
    ui.startSld = startSld;
    ui.goalSld = goalSld;
    ui.startValH = startValH;
    ui.goalValH = goalValH;
    ui.stepSld = stepSld;
    ui.stepTxt = stepTxt;
    ui.iterSld = iterSld;
    ui.iterTxt = iterTxt;
    ui.biasSld = biasSld;
    ui.biasTxt = biasTxt;
    ui.rewireSld = rewireSld;
    ui.rewireTxt = rewireTxt;
    ui.showTreeChk = showTreeChk;
    ui.animSpeedSld = animSpeedSld;
    ui.statusTxt = statusTxt;
    ui.progBG = progBG;
    ui.progFG = progFG;
    ui.statsTxt = statsTxt;
end

% --- UI Helpers ---
function h=mkBtn(p,s,pos,bg,cb)
    h=uicontrol(p,'Style','pushbutton','String',s,'Units','normalized','Position',pos,...
        'FontSize',9,'FontWeight','bold','BackgroundColor',bg,'ForegroundColor',[1 1 1],'Callback',cb);
end

function mkHdr(p,s,y,bg,fg)
    uicontrol(p,'Style','text','String',s,'Units','normalized','Position',[0 y 1 0.020],...
        'FontSize',8,'FontWeight','bold','HorizontalAlign','left','BackgroundColor',bg,'ForegroundColor',fg);
end
