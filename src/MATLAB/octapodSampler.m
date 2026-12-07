% ═══════════════════════════════════════════════════════════════════════
%  Halton-sequence Configuration-Space Sampler for Octapod Spider Robot
%  C-space = SE(3) × R^24   (30 dimensions total)
%
%  Requires: MATLAB Robotics System Toolbox
% ═══════════════════════════════════════════════════════════════════════
function octapodSampler()

robot  = buildOctapodRobot();
q0     = homeConfiguration(robot);
movIdx = find(~cellfun(@(b) strcmp(b.Joint.Type,'fixed'), robot.Bodies));

jLim = cell2mat(arrayfun(@(i) rad2deg(robot.Bodies{i}.Joint.PositionLimits), ...
    movIdx, 'UniformOutput', false)');

allLo = [-0.50;-0.50;-0.20;-30;-30;-180; jLim(:,1)];
allHi = [ 0.50; 0.50; 0.30; 30; 30; 180; jLim(:,2)];

samples=[];  stopFlag=false;  animPts=[];  animPt=0;  animFrac=0;
isFullscr=false;  showPts=false;  lastCfg=[];
axR_pos=[0.282 0.360 0.712 0.628];  tblPnl_pos=[0.282 0.005 0.712 0.348];

BG=[0.94 0.95 0.98]; BG2=[0.88 0.91 0.97]; BG3=[0.97 0.97 1.00];
BLUE=[0.08 0.38 0.82]; LBLUE=[0.22 0.55 0.95];
ORG=[0.94 0.46 0.06]; GRN=[0.06 0.68 0.34]; RED=[0.84 0.14 0.18];
AMB=[0.78 0.44 0.00]; PUR=[0.50 0.12 0.72];
TXT=[0.10 0.12 0.22]; TXT2=[0.28 0.34 0.52]; DIM_C=[0.50 0.55 0.68];
WHT=[1 1 1];  TEAL=[0.00 0.58 0.62];  DTEAL=[0.00 0.38 0.42];

legClrs=[0.92 0.28 0.28;0.96 0.58 0.12;0.16 0.74 0.36;0.16 0.55 0.92;
         0.70 0.18 0.78;0.86 0.72 0.04;0.10 0.74 0.66;0.90 0.32 0.54];

fig = figure('Name','Octapod · C-Space Sampler · SE(3)×R²⁴ · Halton', ...
    'NumberTitle','off','Color',BG,'Position',[30 30 1640 920], ...
    'CloseRequestFcn',@(~,~) closeFig());

set(fig, 'WindowScrollWheelFcn', @(~,~) []);

axR = axes('Parent',fig,'Units','normalized','Position',axR_pos);
hold(axR,'on'); rotate3d(axR,'on');
renderAt([0 0 0 0 0 0, rad2deg(q0')]);

fsBtn = mkBtn(fig,'⛶  Fullscreen',[0.895 0.958 0.098 0.030],LBLUE,@toggleFullscreen);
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
mkBtn(pnl,'⬡  Generate Halton Samples',[0.04 0.772 0.92 0.046],ORG,@generateCB);
statusTxt = mkTxt(pnl,'Ready — enter N and press Generate',[0.04 0.744 0.92 0.022],7.5,BG,DIM_C);

showPtsBtn = mkBtn(pnl,'◉  Show Sample Points  [ OFF ]', ...
    [0.04 0.708 0.92 0.030],DTEAL,@toggleShowPts);
showPtsBtn.Enable = 'off';

mkHdr(pnl,'  ANIMATE POINTS',[0.82 0.96 0.88],0.678,[0.03 0.44 0.22]);
mkTxt(pnl,'Animates 10 randomly selected sample points',[0.04 0.656 0.92 0.018],7,BG,DIM_C);
mkTxt(pnl,'Transition Speed',[0.04 0.628 0.50 0.022],8.5,BG,TXT);
mkTxt(pnl,'Slow ←→ Fast',[0.55 0.628 0.40 0.022],7,BG,TXT2);
speedSld = uicontrol(pnl,'Style','slider','Min',3,'Max',40,'Value',18, ...
    'Units','normalized','Position',[0.04 0.600 0.92 0.024],'BackgroundColor',LBLUE);
animBtn = mkBtn(pnl,'▶  ANIMATE',[0.04 0.550 0.44 0.042],GRN,@animateCB);
animBtn.Enable='off';
sBtn = mkBtn(pnl,'■  STOP',[0.52 0.550 0.44 0.042],RED,@(~,~)doStop());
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

    function generateCB(~,~)
        N=round(str2double(nEdit.String));
        if isnan(N)||N<1||N>50000
            statusTxt.String='⚠  Enter N between 1 and 50 000'; statusTxt.ForegroundColor=RED; return
        end
        statusTxt.String=sprintf('Generating %d Halton points …',N);
        statusTxt.ForegroundColor=ORG; drawnow;
        H=haltonSeq(N,30);
        samples=allLo'+ H.*(allHi-allLo)';
        nAnim=min(10,N);
        samples(1:nAnim,:)=samples(sort(randperm(N,nAnim)),:);
        animPts=samples(1:nAnim,1:3); animPt=0; animFrac=0;
        tbl.Data=[num2cell((1:N)'),num2cell(round(samples,3))];
        animBtn.Enable='on'; sBtn.Enable='on'; showPtsBtn.Enable='on';
        ptTxt.String=sprintf('0 / %d',nAnim); progFG.Position(3)=0.001;
        statusTxt.String=sprintf('✓  %d points generated  ·  Animate first %d  →',N,nAnim);
        statusTxt.ForegroundColor=GRN;
        if ~isempty(lastCfg), renderAt(lastCfg); end
    end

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

    function animateCB(~,~)
        if isempty(samples), return; end
        stopFlag=false; animBtn.Enable='off';
        nAnim=min(10,size(samples,1)); nFrames=max(3,round(speedSld.Value));
        for pt=1:nAnim
            if stopFlag, break; end
            cfg=samples(pt,:);
            ptTxt.String=sprintf('Point  %d / %d',pt,nAnim);
            progFG.Position(3)=max(0.001,(pt-1)/nAnim);
            statusTxt.String=sprintf('▶  Waypoint %d of %d',pt,nAnim);
            statusTxt.ForegroundColor=GRN;
            if pt==1
                animPt=1; animFrac=1; renderAt(cfg); updateCfgDisplay(cfg); pause(0.30);
            else
                prev=samples(pt-1,:);
                for f=1:nFrames
                    if stopFlag, break; end
                    t=f/nFrames; animPt=pt; animFrac=t;
                    renderAt(prev+t*(cfg-prev)); updateCfgDisplay(prev+t*(cfg-prev));
                end
            end
            if ~stopFlag
                animPt=pt; animFrac=1; renderAt(cfg); updateCfgDisplay(cfg);
                progFG.Position(3)=max(0.001,pt/nAnim); pause(0.25);
            end
        end
        animBtn.Enable='on';
        if ~stopFlag
            ptTxt.String=sprintf('✓  Done — %d waypoints visited',nAnim);
            statusTxt.String='✓  Animation complete';
            statusTxt.ForegroundColor=GRN; progFG.Position(3)=1.0;
        end
    end

    function doStop()
        stopFlag=true; animBtn.Enable='on';
        statusTxt.String='■  Stopped'; statusTxt.ForegroundColor=RED;
    end

    function renderAt(cfg)
        lastCfg = cfg;
        cla(axR);
        show(robot,deg2rad(cfg(7:30)'),'Parent',axR,'PreservePlot',false,'Visuals','on','Frames','off');
        hg=hgtransform('Parent',axR,'Matrix',trvec2tform(cfg(1:3))*eul2tform(deg2rad(cfg(4:6)),'ZYX'));
        ch=get(axR,'Children'); set(ch(ch~=hg),'Parent',hg);
        set(axR,'Color',[0.97 0.98 1.00],'GridColor',[0.72 0.76 0.86],'GridAlpha',0.5, ...
            'XColor',[0.20 0.28 0.50],'YColor',[0.20 0.28 0.50],'ZColor',[0.20 0.28 0.50]);
        grid(axR,'on'); axis(axR,'equal');
        set(axR,'XLim',[-0.62 0.62],'YLim',[-0.62 0.62],'ZLim',[-0.42 0.52]);
        view(axR,145,25);
        xlabel(axR,'X (m)','FontWeight','bold','Color',[0.20 0.28 0.50]);
        ylabel(axR,'Y (m)','FontWeight','bold','Color',[0.20 0.28 0.50]);
        zlabel(axR,'Z (m)','FontWeight','bold','Color',[0.20 0.28 0.50]);
        arrayfun(@(d) camlight(axR,d{1}),{'headlight','left','right'}); lighting(axR,'gouraud');
        gS=0.75; z=-0.33;
        patch(axR,gS*[-1 1 1 -1],gS*[-1 -1 1 1],[z z z z], ...
            'FaceColor',[0.88 0.90 0.94],'FaceAlpha',0.85,'EdgeColor','none');
        gv=-gS:0.1:gS; gc=[0.70 0.74 0.84 0.55];
        for g=gv
            plot3(axR,[g g],[-gS gS],[z z],'Color',gc,'LineWidth',0.5);
            plot3(axR,[-gS gS],[g g],[z z],'Color',gc,'LineWidth',0.5);
        end
        axClr=[[0.88 0.14 0.14];[0.10 0.68 0.22];[0.12 0.36 0.88]];
        axDir=[.14 0 0; 0 .14 0; 0 0 .14]; axLbl={'X','Y','Z'};
        axPos=[.16 0 z+.012; 0 .16 z+.012; 0 0 z+.155];
        for a=1:3
            quiver3(axR,0,0,z+.012,axDir(a,1),axDir(a,2),axDir(a,3), ...
                'Color',axClr(a,:),'LineWidth',2.5,'MaxHeadSize',0.4,'AutoScale','off');
            text(axR,axPos(a,1),axPos(a,2),axPos(a,3),axLbl{a}, ...
                'Color',axClr(a,:),'FontSize',8,'FontWeight','bold');
        end
        if showPts && ~isempty(samples)
            drawSampleCloud();
        end
        drawWaypointOverlay(z);
        rotate3d(axR,'on');
        drawnow;
    end

    function drawSampleCloud()
        N = size(samples,1);
        sx = samples(:,1);
        sy = samples(:,2);
        sz = samples(:,3);
        scatter3(axR, sx, sy, sz, 18, ...
            repmat([0.00 0.72 0.78], N, 1), ...
            'filled', 'MarkerFaceAlpha', 0.55, 'MarkerEdgeAlpha', 0);
        text(axR, 0.60, -0.58, -0.38, sprintf('N = %d pts', N), ...
            'FontSize', 7.5, 'Color', [0.00 0.50 0.56], ...
            'FontWeight', 'bold', 'HorizontalAlignment', 'right');
    end

    function drawWaypointOverlay(gz)
        if isempty(animPts), return; end
        px=animPts(:,1); py=animPts(:,2); pz=animPts(:,3); nW=size(animPts,1);
        plot3(axR,px,py,pz,'--','Color',[0.56 0.28 0.82 0.65],'LineWidth',1.4);
        if animPt>=2
            plot3(axR,px(1:min(animPt,nW)),py(1:min(animPt,nW)),pz(1:min(animPt,nW)), ...
                '-','Color',[0.06 0.68 0.34 0.95],'LineWidth',2.8);
        end
        CLR=[0.58 0.64 0.80; 0.06 0.68 0.34; 0.94 0.56 0.04];
        for w=1:nW
            if animPt==0||w>animPt,      ci=1; msz=9;
            elseif w<animPt,             ci=2; msz=10;
            else,                        ci=3; msz=15; end
            clr=CLR(ci,:);
            plot3(axR,[px(w) px(w)],[py(w) py(w)],[pz(w) gz],':','Color',[clr 0.35],'LineWidth',0.9);
            plot3(axR,px(w),py(w),pz(w),'o','MarkerSize',msz,'MarkerFaceColor',clr, ...
                'MarkerEdgeColor',[0.25 0.28 0.38],'LineWidth',1.2);
            text(axR,px(w)+0.035,py(w)+0.025,pz(w)+0.045,sprintf('P%d',w), ...
                'Color',[0.12 0.16 0.36],'FontSize',8,'FontWeight','bold');
        end
        if animPt>=2&&animFrac<1
            ip=animPts(animPt-1,:)+animFrac*(animPts(animPt,:)-animPts(animPt-1,:));
            plot3(axR,ip(1),ip(2),ip(3),'d','MarkerSize',12,'MarkerFaceColor',[0.92 0.22 0.28], ...
                'MarkerEdgeColor',[0.20 0.22 0.32],'LineWidth',1.4);
        end
    end

    function updateCfgDisplay(cfg)
        fmts={'%.3f','%.3f','%.3f','%+.1f','%+.1f','%+.1f'};
        for i=1:6, cfgH(i).String=sprintf(fmts{i},cfg(i)); end
        for lg=1:8, legMeanH(lg).String=sprintf('%+.0f°',mean(cfg(6+(lg-1)*3+(1:3)))); end
    end

    function toggleFullscreen(~,~)
        isFullscr=~isFullscr;
        if isFullscr
            axR.Position=[0.002 0.002 0.996 0.952];
            tblPnl.Visible='off'; pnl.Visible='off';
            fsBtn.String='⊠  Exit Fullscreen'; fsBtn.BackgroundColor=RED;
            fsBtn.Position=[0.002 0.958 0.200 0.030];
        else
            axR.Position=axR_pos;
            tblPnl.Visible='on'; pnl.Visible='on';
            fsBtn.String='⛶  Fullscreen'; fsBtn.BackgroundColor=LBLUE;
            fsBtn.Position=[0.895 0.958 0.098 0.030];
        end
        rotate3d(axR,'on');
    end

    function closeFig(), stopFlag=true; pause(0.05); delete(fig); end
end

function H=haltonSeq(n,d)
P=[2 3 5 7 11 13 17 19 23 29 31 37 41 43 47 53 59 61 67 71 73 79 83 89 97 101 103 107 109 113];
H=zeros(n,d);
for j=1:d, b=P(j);
    for i=1:n, f=1;r=0;k=i;
        while k>0,f=f/b;r=r+f*mod(k,b);k=floor(k/b);end; H(i,j)=r;
    end
end
end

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

function robot=buildOctapodRobot()
cL=0.22;cW=0.16;cH=0.014;sL=0.026;sW=0.013;sH=0.026;
ld=[0.035 0.115 0.130 0.020 0.016 0.016 0.012;
    0.032 0.105 0.120 0.019 0.015 0.015 0.011;
    0.030 0.095 0.110 0.018 0.014 0.014 0.010;
    0.032 0.108 0.125 0.019 0.015 0.015 0.011];
mA=deg2rad([35 -35 75 -75 115 -115 150 -150]); pM=[1 1 2 2 3 3 4 4];
robot=rigidBodyTree('DataFormat','column');
ch=rigidBody('chassis'); ch.Joint=rigidBodyJoint('chassis_fixed','fixed');
addVisual(ch,'Box',[cL cW cH],eye(4));
for cx=[-1 1],for cy=[-1 1]
    addVisual(ch,'Box',[0.025 0.025 cH*1.01],trvec2tform([cx*cL*0.44,cy*cW*0.44,0])*eul2tform([pi/4 0 0],'ZYX'));
end;end
for cy=[-1 1], addVisual(ch,'Box',[cL*0.85 0.006 0.008],trvec2tform([0,cy*(cW/2-.003),-(cH/2+.004)])); end
for mx=linspace(-cL*0.3,cL*0.3,4),for my=[-cW*0.25 cW*0.25]
    addVisual(ch,'Cylinder',[0.003 0.002],trvec2tform([mx,my,cH/2]));
end;end
robot.BaseName='base'; addBody(robot,ch,'base');
fxB(robot,'control_unit','chassis',trvec2tform([cL*.18,0,cH/2+.015]), ...
    {{'Box',[.055 .042 .030],eye(4)},{'Cylinder',[.003 .012],trvec2tform([.016 0 .021])}, ...
     {'Cylinder',[.003 .012],trvec2tform([-.011 0 .021])}});
fxB(robot,'power_source','chassis',trvec2tform([-cL*.18,0,cH/2+.015]), ...
    {{'Box',[.055 .042 .030],eye(4)},{'Box',[.010 .020 .006],trvec2tform([-.025 0 .003])}});
for k=1:8
    p=pM(k); pfx=sprintf('leg%d',k);
    fxB(robot,[pfx '_bracket'],'chassis', ...
        trvec2tform([(cL/2-.015)*cos(mA(k)),(cW/2-.010)*sin(mA(k)),-cH*.25]),{{'Box',[.018 .024 .016],eye(4)}});
    buildLeg(robot,pfx,p,mA(k),ld,sL,sW,sH);
end
fprintf('Octapod built: %d bodies, %d DOF  |  C = SE(3) × R^24\n',robot.NumBodies,numel(homeConfiguration(robot)));
end

function buildLeg(robot,pfx,p,mA,ld,sL,sW,sH)
cl=ld(p,1);fl=ld(p,2);tl=ld(p,3);fw=ld(p,4);fh=ld(p,5);tw=ld(p,6);th=ld(p,7);
cb=revB([pfx '_coxa_link'],[pfx '_coxa'],[0 0 1],[-45 45],0,eul2tform([mA 0 0],'ZYX'));
addVisual(cb,'Box',[sL sW sH],eye(4));
addVisual(cb,'Box',[cl .020 .018],trvec2tform([cl/2+sL/2 0 0]));
for s=[.35 -.35], addVisual(cb,'Cylinder',[.003 sH*1.02],trvec2tform([sL*s 0 0])); end
addBody(robot,cb,[pfx '_bracket']);
fb=revB([pfx '_femur_link'],[pfx '_femur'],[0 1 0],[-30 90],45,trvec2tform([cl+sL/2 0 0]));
addVisual(fb,'Box',[sL sW sH],eye(4));
addVisual(fb,'Box',[fl fw fh],trvec2tform([fl/2+sL/2 0 0]));
for s=[-1 1], addVisual(fb,'Box',[fl*.85 .002 fh*1.4],trvec2tform([fl/2+sL/2,s*(fw/2+.001),0])); end
addVisual(fb,'Cylinder',[.004 fw*1.3],eul2tform([pi/2 0 0],'ZYX'));
addVisual(fb,'Sphere',fw*.55,trvec2tform([fl+sL/2 0 0]));
addBody(robot,fb,[pfx '_coxa_link']);
tb=revB([pfx '_tibia_link'],[pfx '_tibia'],[0 1 0],[0 150],75,trvec2tform([fl+sL/2 0 0]));
addVisual(tb,'Box',[sL*.9 sW*.9 sH*.9],eye(4));
addVisual(tb,'Box',[tl tw th],trvec2tform([tl/2+sL*.45 0 0]));
for s=[-1 1], addVisual(tb,'Box',[tl*.80 .002 th*1.3],trvec2tform([tl/2+sL*.45,s*(tw/2+.001),0])); end
addVisual(tb,'Cylinder',[.0035 tw*1.3],eul2tform([pi/2 0 0],'ZYX'));
fo=tl+sL*.45;
addVisual(tb,'Box',[.022 .016 .005],trvec2tform([fo+.008 0 -th*.4]));
for s=[-1 1], addVisual(tb,'Box',[.015 .003 .008], ...
    trvec2tform([fo+.018 s*.005 -th*.6])*eul2tform([0 deg2rad(15) 0],'ZYX')); end
addVisual(tb,'Sphere',.004,trvec2tform([fo+.024 0 -th*.7]));
addBody(robot,tb,[pfx '_femur_link']);
end

function b=revB(bn,jn,ax,lims,home,T)
b=rigidBody(bn); j=rigidBodyJoint(jn,'revolute');
j.JointAxis=ax; j.PositionLimits=deg2rad(lims); j.HomePosition=deg2rad(home);
setFixedTransform(j,T); b.Joint=j;
end

function fxB(robot,name,parent,T,vis)
b=rigidBody(name); j=rigidBodyJoint([name '_fixed'],'fixed');
setFixedTransform(j,T); b.Joint=j;
for i=1:numel(vis), addVisual(b,vis{i}{1},vis{i}{2},vis{i}{3}); end
addBody(robot,b,parent);
end