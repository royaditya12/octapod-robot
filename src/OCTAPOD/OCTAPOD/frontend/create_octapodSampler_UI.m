function ui = create_octapodSampler_UI(callbacks)
    % create_octapodSampler_UI - Builds the interface for octapodSampler
    
    BG=[0.94 0.95 0.98]; BG2=[0.88 0.91 0.97]; BG3=[0.97 0.97 1.00];
    BLUE=[0.08 0.38 0.82]; LBLUE=[0.22 0.55 0.95];
    ORG=[0.94 0.46 0.06]; GRN=[0.06 0.68 0.34]; RED=[0.84 0.14 0.18];
    AMB=[0.78 0.44 0.00]; PUR=[0.50 0.12 0.72];
    TXT=[0.10 0.12 0.22]; TXT2=[0.28 0.34 0.52]; DIM_C=[0.50 0.55 0.68];
    WHT=[1 1 1];  TEAL=[0.00 0.58 0.62];  DTEAL=[0.00 0.38 0.42];

    legClrs=[0.92 0.28 0.28;0.96 0.58 0.12;0.16 0.74 0.36;0.16 0.55 0.92;
             0.70 0.18 0.78;0.86 0.72 0.04;0.10 0.74 0.66;0.90 0.32 0.54];

    axR_pos=[0.282 0.360 0.712 0.628];  tblPnl_pos=[0.282 0.005 0.712 0.348];
    
    fig = figure('Name','Octapod · C-Space Sampler · SE(3)×R²⁴ · Halton', ...
        'NumberTitle','off','Color',BG,'Position',[30 30 1640 920], ...
        'CloseRequestFcn',callbacks.closeFig);

    set(fig, 'WindowScrollWheelFcn', @(~,~) []);

    axR = axes('Parent',fig,'Units','normalized','Position',axR_pos);
    hold(axR,'on'); rotate3d(axR,'on');

    fsBtn = mkBtn(fig,'⛶  Fullscreen',[0.895 0.958 0.098 0.030],LBLUE,callbacks.toggleFullscreen);
    mkTxt(fig,'🖱  Click & drag to rotate', ...
        [0.284 0.958 0.605 0.028],7.5,BG,TXT2);

    tblPnl = uipanel(fig,'Title','','BorderType','line','HighlightColor',[0.70 0.76 0.90], ...
        'BackgroundColor',BG3,'Units','normalized','Position',tblPnl_pos);
    segN={'CX','FM','TB'};
    jCols=arrayfun(@(k) sprintf('L%d_%s',ceil(k/3),segN{mod(k-1,3)+1}),1:24,'UniformOutput',false);
    tbl = uitable(tblPnl,'Units','normalized','Position',[0 0 1 1], ...
        'ColumnName',[{'#','X(m)','Y(m)','Z(m)','Roll°','Pitch°','Yaw°'},jCols], ...
        'ColumnWidth',num2cell([32,54,54,54,50,52,54,repmat(44,1,24)]), ...
        'Data',{},'RowName',{},'FontSize',7.5,'Enable','inactive', ...
        'BackgroundColor',[[0.99 0.99 1.00];[0.91 0.94 0.99]],'ForegroundColor',TXT);

    pnl = uipanel(fig,'Title','','BorderType','none','BackgroundColor',BG, ...
        'Units','normalized','Position',[0 0 0.275 1]);

    mkTxt(pnl,'  ⬡  OCTAPOD  C-SPACE  SAMPLER',[0 0.964 1 0.034],11.5,BLUE,WHT);
    mkTxt(pnl,'SE(3) × R²⁴  ·  Halton Sequence',[0 0.942 1 0.020],8,[0.86 0.90 0.98],BLUE);

    mkHdr(pnl,'  GENERATE SAMPLES',[0.82 0.88 0.98],0.912,BLUE);
    mkTxt(pnl,'Number of Sample Points  N',[0.04 0.876 0.92 0.024],9.5,BG,TXT);
    nBG  = uipanel(pnl,'BorderType','line','HighlightColor',LBLUE,'BackgroundColor',WHT, ...
        'Units','normalized','Position',[0.04 0.826 0.58 0.044]);
    nEdit = uicontrol(nBG,'Style','edit','String','100','Units','normalized', ...
        'Position',[0.04 0.06 0.92 0.88],'FontSize',17,'FontWeight','bold', ...
        'HorizontalAlignment','center','BackgroundColor',WHT,'ForegroundColor',[0.05 0.22 0.58]);
    mkTxt(pnl,'samples',[0.65 0.834 0.31 0.026],9,BG,TXT2);
    mkBtn(pnl,'⬡  Generate Halton Samples',[0.04 0.772 0.92 0.046],ORG,callbacks.generateCB);
    statusTxt = mkTxt(pnl,'Ready — enter N and press Generate',[0.04 0.744 0.92 0.022],7.5,BG,DIM_C);

    showPtsBtn = mkBtn(pnl,'◉  Show Sample Points  [ OFF ]', ...
        [0.04 0.708 0.92 0.030],DTEAL,callbacks.toggleShowPts);
    showPtsBtn.Enable = 'off';

    mkHdr(pnl,'  ANIMATE POINTS',[0.82 0.96 0.88],0.678,[0.03 0.44 0.22]);
    mkTxt(pnl,'Animates 10 randomly selected sample points',[0.04 0.656 0.92 0.018],7,BG,DIM_C);
    mkTxt(pnl,'Transition Speed',[0.04 0.628 0.50 0.022],8.5,BG,TXT);
    mkTxt(pnl,'Slow ←→ Fast',[0.55 0.628 0.40 0.022],7,BG,TXT2);
    speedSld = uicontrol(pnl,'Style','slider','Min',3,'Max',40,'Value',18, ...
        'Units','normalized','Position',[0.04 0.600 0.92 0.024],'BackgroundColor',LBLUE);
    animBtn = mkBtn(pnl,'▶  ANIMATE',[0.04 0.550 0.44 0.042],GRN,callbacks.animateCB);
    animBtn.Enable='off';
    sBtn = mkBtn(pnl,'■  STOP',[0.52 0.550 0.44 0.042],RED,callbacks.doStop);
    sBtn.Enable='off';
    mkTxt(pnl,'Progress',[0.04 0.522 0.36 0.022],7.5,BG,TXT2);
    ptTxt   = mkTxt(pnl,'—',[0.44 0.522 0.52 0.022],8,BG,AMB);
    progBG  = uipanel(pnl,'BorderType','none','BackgroundColor',[0.82 0.86 0.94], ...
        'Units','normalized','Position',[0.04 0.502 0.92 0.016]);
    progFG  = uipanel(progBG,'BorderType','none','BackgroundColor',GRN, ...
        'Units','normalized','Position',[0 0 0.001 1]);

    mkHdr(pnl,'  CURRENT CONFIGURATION',[0.94 0.88 0.98],0.472,PUR);
    se3Info = {'X','m';'Y','m';'Z','m';'Roll','°';'Pitch','°';'Yaw','°'};
    cfgH = gobjects(6,1);
    y = 0.450;
    for i = 1:6
        uicontrol(pnl,'Style','text','String','','Units','normalized', ...
            'Position',[0.03 y 0.94 0.022],'BackgroundColor',BG2);
        mkTxt(pnl,sprintf('%s  (%s)',se3Info{i,1},se3Info{i,2}),[0.06 y+.002 0.44 0.018],7.5,BG2,TXT2);
        cfgH(i)=mkTxt(pnl,'0.000',[0.52 y+.002 0.42 0.018],8.5,BG2,AMB);
        y = y-0.026;
    end
    mkTxt(pnl,'Joint Summary  (mean angle per leg)',[0.04 y 0.92 0.020],7,BG,[0.32 0.36 0.56]);
    y = y-0.030;
    legMeanH = gobjects(8,1);
    for lg=1:8
        xP=0.03+mod(lg-1,4)*0.240; yP=y-floor((lg-1)/4)*0.048;
        uicontrol(pnl,'Style','text','String',sprintf('L%d',lg),'Units','normalized', ...
            'Position',[xP yP 0.075 0.036],'FontSize',6.5,'FontWeight','bold', ...
            'HorizontalAlignment','center','BackgroundColor',legClrs(lg,:),'ForegroundColor',WHT);
        legMeanH(lg)=uicontrol(pnl,'Style','text','String','—°','Units','normalized', ...
            'Position',[xP+0.078 yP 0.150 0.036],'FontSize',6.5,'FontWeight','bold', ...
            'HorizontalAlignment','center','BackgroundColor',BG2,'ForegroundColor',GRN);
    end
    mkTxt(pnl,'C = SE(3) × R²⁴  ·  dim = 30',[0 0 1 0.020],7,[0.86 0.90 0.98],BLUE);

    % Repack
    ui = struct();
    ui.fig = fig;
    ui.axR = axR;
    ui.tblPnl = tblPnl;
    ui.pnl = pnl;
    ui.tbl = tbl;
    ui.nEdit = nEdit;
    ui.statusTxt = statusTxt;
    ui.showPtsBtn = showPtsBtn;
    ui.speedSld = speedSld;
    ui.animBtn = animBtn;
    ui.sBtn = sBtn;
    ui.ptTxt = ptTxt;
    ui.progBG = progBG;
    ui.progFG = progFG;
    ui.cfgH = cfgH;
    ui.legMeanH = legMeanH;
    ui.fsBtn = fsBtn;
    ui.axR_pos = axR_pos;
    ui.tblPnl_pos = tblPnl_pos;
end

% --- UI Helper Functions ---
function h=mkTxt(p,s,pos,fs,bg,fg)
h=uicontrol(p,'Style','text','String',s,'Units','normalized','Position',pos, ...
    'FontSize',fs,'BackgroundColor',bg,'ForegroundColor',fg,'HorizontalAlignment','left');
end

function h=mkBtn(p,s,pos,bg,cb)
h=uicontrol(p,'Style','pushbutton','String',s,'Units','normalized','Position',pos, ...
    'FontSize',10,'FontWeight','bold','BackgroundColor',bg,'ForegroundColor',[1 1 1],'Callback',cb);
end

function mkHdr(p,s,bg,y,fg)
uicontrol(p,'Style','text','String',s,'Units','normalized','Position',[0 y 1 0.024], ...
    'FontSize',8.5,'FontWeight','bold','HorizontalAlignment','left','BackgroundColor',bg,'ForegroundColor',fg);
end
