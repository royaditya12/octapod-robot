% Configuration Space: SE(3) × R^24
% SE(3) = base pose in world (3 translation + 3 rotation)
% R^24  = 24 bounded revolute joints (8 legs × 3)

function octapodGUI()
robot  = buildOctapodRobot();
q      = homeConfiguration(robot);
movIdx = find(~cellfun(@(b) strcmp(b.Joint.Type,'fixed'), robot.Bodies));
numQ   = numel(movIdx);
se3 = [0 0 0  0 0 0];
se3Cfg = {'X',   -0.50,  0.50, '%.3f', 'm' ;
          'Y',   -0.50,  0.50, '%.3f', 'm' ;
          'Z',   -0.20,  0.30, '%.3f', 'm' ;
          'Roll', -30,    30,  '%+.1f','°' ;
          'Pitch',-30,    30,  '%+.1f','°' ;
          'Yaw', -180,   180,  '%+.1f','°' };
fig = figure('Name','Octapod Spider Robot  |  C = SE(3) × R²⁴', ...
    'NumberTitle','off','Color',[0.08 0.10 0.18], ...
    'Position',[60 60 1540 840],'CloseRequestFcn',@(~,~) delete(gcf));
axR = axes('Parent',fig,'Units','normalized','Position',[0.28 0.04 0.71 0.92]);
hold(axR,'on');
renderView();
BG   = [0.10 0.12 0.20];   
BG2  = [0.14 0.17 0.27];  
BGS  = [0.15 0.11 0.07];   
ACC  = [0.20 0.55 1.00];   
SE3A = [1.00 0.55 0.15];   
GRN  = [0.15 0.90 0.55];   
ORG  = [1.00 0.78 0.25];   
pnl = uipanel(fig,'Title','','BorderType','none', ...
    'BackgroundColor',BG,'Units','normalized','Position',[0 0 0.275 1]);

uicontrol(pnl,'Style','text','String','⬡  OCTAPOD  CONTROL', ...
    'Units','normalized','Position',[0 0.962 1 0.036], ...
    'FontSize',11,'FontWeight','bold','HorizontalAlignment','center', ...
    'BackgroundColor',[0.13 0.40 0.85],'ForegroundColor',[1 1 1]);

uicontrol(pnl,'Style','text','String','SE(3)  —  Base Pose in World', ...
    'Units','normalized','Position',[0 0.940 1 0.020], ...
    'FontSize',8,'FontWeight','bold','HorizontalAlignment','center', ...
    'BackgroundColor',[0.18 0.12 0.04],'ForegroundColor',SE3A);

se3H   = gobjects(6,1);   
se3VH  = gobjects(6,1);   
se3RH  = 0.040;          
for i = 1:6
    yP  = 0.940 - i*se3RH;
    lo  = se3Cfg{i,2};  hi = se3Cfg{i,3};

    uicontrol(pnl,'Style','text','String','','Units','normalized', ...
        'Position',[0.01 yP+se3RH*.06 0.98 se3RH*.86],'BackgroundColor',BGS);

    uicontrol(pnl,'Style','text','String',se3Cfg{i,1}, ...
        'Units','normalized','Position',[0.02 yP+se3RH*.18 0.11 se3RH*.64], ...
        'FontSize',8,'FontWeight','bold','HorizontalAlignment','center', ...
        'BackgroundColor',[0.28 0.18 0.04],'ForegroundColor',SE3A);

    uicontrol(pnl,'Style','text','String',se3Cfg{i,5}, ...
        'Units','normalized','Position',[0.14 yP+se3RH*.18 0.07 se3RH*.64], ...
        'FontSize',7,'HorizontalAlignment','center', ...
        'BackgroundColor',BGS,'ForegroundColor',[0.65 0.55 0.35]);

    uicontrol(pnl,'Style','text','String',num2str(lo), ...
        'Units','normalized','Position',[0.22 yP+se3RH*.18 0.08 se3RH*.64], ...
        'FontSize',6,'HorizontalAlignment','center', ...
        'BackgroundColor',BGS,'ForegroundColor',[0.50 0.45 0.35]);
    uicontrol(pnl,'Style','text','String',num2str(hi), ...
        'Units','normalized','Position',[0.74 yP+se3RH*.18 0.08 se3RH*.64], ...
        'FontSize',6,'HorizontalAlignment','center', ...
        'BackgroundColor',BGS,'ForegroundColor',[0.50 0.45 0.35]);

    se3H(i) = uicontrol(pnl,'Style','slider', ...
        'Min',lo,'Max',hi,'Value',0, ...
        'Units','normalized','Position',[0.31 yP+se3RH*.28 0.43 se3RH*.50], ...
        'Tag',num2str(i),'Callback',@se3CB,'BackgroundColor',SE3A);

    se3VH(i) = uicontrol(pnl,'Style','text', ...
        'String',sprintf([se3Cfg{i,4} se3Cfg{i,5}], 0), ...
        'Units','normalized','Position',[0.85 yP+se3RH*.14 0.13 se3RH*.72], ...
        'FontSize',7,'FontWeight','bold','HorizontalAlignment','center', ...
        'BackgroundColor',[0.10 0.07 0.02],'ForegroundColor',ORG);
end

uicontrol(pnl,'Style','text','String','', ...
    'Units','normalized','Position',[0.02 0.693 0.96 0.004], ...
    'BackgroundColor',[0.32 0.22 0.08]);

uicontrol(pnl,'Style','text','String','R²⁴  —  Joint Angles  (degrees)', ...
    'Units','normalized','Position',[0 0.672 1 0.020], ...
    'FontSize',8,'FontWeight','bold','HorizontalAlignment','center', ...
    'BackgroundColor',BG,'ForegroundColor',[0.55 0.65 0.85]);

sliderH  = gobjects(numQ,1);
valTextH = gobjects(numQ,1);
rowH     = 0.669 / numQ;  

legClrs = [0.85 0.30 0.30; 0.85 0.55 0.20; 0.30 0.80 0.40;
           0.25 0.65 0.95; 0.80 0.30 0.80; 0.95 0.80 0.20;
           0.30 0.85 0.75; 0.95 0.45 0.55];
segTag  = {'CX','FM','TB'};

for j = 1:numQ
    yP   = 0.670 - j*rowH;
    leg  = ceil(j/3);  seg = mod(j-1,3)+1;
    bIdx = movIdx(j);
    lims = rad2deg(robot.Bodies{bIdx}.Joint.PositionLimits);
    val  = rad2deg(q(j));
    clr  = legClrs(leg,:);

    uicontrol(pnl,'Style','text','String','','Units','normalized', ...
        'Position',[0.01 yP+rowH*.05 0.98 rowH*.88],'BackgroundColor',BG2);
    uicontrol(pnl,'Style','text','String',sprintf('L%d',leg), ...
        'Units','normalized','Position',[0.02 yP+rowH*.15 0.09 rowH*.70], ...
        'FontSize',7,'FontWeight','bold','HorizontalAlignment','center', ...
        'BackgroundColor',clr,'ForegroundColor',[0.05 0.05 0.10]);
    uicontrol(pnl,'Style','text','String',segTag{seg}, ...
        'Units','normalized','Position',[0.12 yP+rowH*.15 0.09 rowH*.70], ...
        'FontSize',7,'FontWeight','bold','HorizontalAlignment','center', ...
        'BackgroundColor',[0.18 0.22 0.35],'ForegroundColor',clr);
    uicontrol(pnl,'Style','text','String',sprintf('%+.0f',lims(1)), ...
        'Units','normalized','Position',[0.22 yP+rowH*.15 0.09 rowH*.70], ...
        'FontSize',6,'HorizontalAlignment','center', ...
        'BackgroundColor',BG2,'ForegroundColor',[0.45 0.50 0.60]);
    uicontrol(pnl,'Style','text','String',sprintf('%+.0f',lims(2)), ...
        'Units','normalized','Position',[0.74 yP+rowH*.15 0.09 rowH*.70], ...
        'FontSize',6,'HorizontalAlignment','center', ...
        'BackgroundColor',BG2,'ForegroundColor',[0.45 0.50 0.60]);
    sliderH(j) = uicontrol(pnl,'Style','slider', ...
        'Min',lims(1),'Max',lims(2),'Value',val, ...
        'Units','normalized','Position',[0.31 yP+rowH*.25 0.43 rowH*.55], ...
        'Tag',num2str(j),'Callback',@sliderCB,'BackgroundColor',ACC);
    valTextH(j) = uicontrol(pnl,'Style','text', ...
        'String',sprintf('%+.1f°',val), ...
        'Units','normalized','Position',[0.84 yP+rowH*.12 0.14 rowH*.76], ...
        'FontSize',7,'FontWeight','bold','HorizontalAlignment','center', ...
        'BackgroundColor',[0.05 0.10 0.15],'ForegroundColor',GRN);
end
    function renderView()
        cla(axR);
        show(robot,q,'Parent',axR,'PreservePlot',false,'Visuals','on','Frames','off');
        T  = trvec2tform(se3(1:3)) * eul2tform(deg2rad(se3(4:6)),'ZYX');
        hg = hgtransform('Parent',axR,'Matrix',T);
        kids = axR.Children;
        set(kids(kids ~= hg),'Parent',hg); 
        set(axR,'Color',[0.06 0.08 0.14],'GridColor',[0.22 0.26 0.35], ...
            'XColor',[0.55 0.62 0.80],'YColor',[0.55 0.62 0.80],'ZColor',[0.55 0.62 0.80]);
        grid(axR,'on'); axis(axR,'equal');
        set(axR,'XLim',[-0.80 0.80],'YLim',[-0.80 0.80],'ZLim',[-0.55 0.60]);
        view(axR,145,25);
        xlabel(axR,'X (m)'); ylabel(axR,'Y (m)'); zlabel(axR,'Z (m)');
        arrayfun(@(d) camlight(axR,d{1}), {'headlight','left','right'});
        lighting(axR,'gouraud');
        gS=0.75; z=-0.32;
        patch(axR,gS*[-1 1 1 -1],gS*[-1 -1 1 1],[z z z z], ...
            'FaceColor',[0.12 0.18 0.14],'FaceAlpha',0.6,'EdgeColor','none');
        gc=[0.20 0.28 0.22 0.5];
        for g=-gS:0.1:gS
            plot3(axR,[g g],[-gS gS],[z z]-.001,'Color',gc,'LineWidth',0.5);
            plot3(axR,[-gS gS],[g g],[z z]-.001,'Color',gc,'LineWidth',0.5);
        end
        quiver3(axR,0,0,z+0.01, 0.08,0,0,'r','LineWidth',1.5,'MaxHeadSize',0.5);
        quiver3(axR,0,0,z+0.01, 0,0.08,0,'g','LineWidth',1.5,'MaxHeadSize',0.5);
        quiver3(axR,0,0,z+0.01, 0,0,0.08,'b','LineWidth',1.5,'MaxHeadSize',0.5);
    end

    function sliderCB(src,~)
        j=str2double(src.Tag); q(j)=deg2rad(src.Value);
        valTextH(j).String=sprintf('%+.1f°',src.Value);
        renderView();
    end

    function se3CB(src,~)
        i = str2double(src.Tag);
        se3(i) = src.Value;
        se3VH(i).String = sprintf([se3Cfg{i,4} se3Cfg{i,5}], src.Value);
        renderView();
    end
end
function robot = buildOctapodRobot()
cL=0.22; cW=0.16; cH=0.014; sL=0.026; sW=0.013; sH=0.026;
legDims=[0.035 0.115 0.130 0.020 0.016 0.016 0.012;
         0.032 0.105 0.120 0.019 0.015 0.015 0.011;
         0.030 0.095 0.110 0.018 0.014 0.014 0.010;
         0.032 0.108 0.125 0.019 0.015 0.015 0.011];
mA=deg2rad([35 -35 75 -75 115 -115 150 -150]); pM=[1 1 2 2 3 3 4 4];
robot=rigidBodyTree('DataFormat','column');

ch=rigidBody('chassis'); ch.Joint=rigidBodyJoint('chassis_fixed','fixed');
addVisual(ch,'Box',[cL cW cH],eye(4));
for cx=[-1 1], for cy=[-1 1]
    addVisual(ch,'Box',[0.025 0.025 cH*1.01],trvec2tform([cx*cL*0.44,cy*cW*0.44,0])*eul2tform([pi/4 0 0],'ZYX'));
end;end
for cy=[-1 1], addVisual(ch,'Box',[cL*0.85 0.006 0.008],trvec2tform([0,cy*(cW/2-.003),-(cH/2+.004)])); end
for mx=linspace(-cL*0.3,cL*0.3,4), for my=[-cW*0.25 cW*0.25]
    addVisual(ch,'Cylinder',[0.003 0.002],trvec2tform([mx,my,cH/2]));
end;end
robot.BaseName='base'; addBody(robot,ch,'base');

fxB(robot,'control_unit','chassis',trvec2tform([cL*.18,0,cH/2+.015]), ...
    {{'Box',[.055 .042 .030],eye(4)},{'Cylinder',[.003 .012],trvec2tform([.016 0 .021])},{'Cylinder',[.003 .012],trvec2tform([-.011 0 .021])}});
fxB(robot,'power_source','chassis',trvec2tform([-cL*.18,0,cH/2+.015]), ...
    {{'Box',[.055 .042 .030],eye(4)},{'Box',[.010 .020 .006],trvec2tform([-.025 0 .003])}});

for k=1:8
    p=pM(k); pfx=sprintf('leg%d',k);
    fxB(robot,[pfx '_bracket'],'chassis',trvec2tform([(cL/2-.015)*cos(mA(k)),(cW/2-.010)*sin(mA(k)),-cH*.25]), ...
        {{'Box',[.018 .024 .016],eye(4)}});
    buildLeg(robot,pfx,p,mA(k),legDims,sL,sW,sH);
end
fprintf('Built: %d bodies, %d DOF  |  Full C-space: SE(3) x R^24\n', ...
    robot.NumBodies, numel(homeConfiguration(robot)));
end

function buildLeg(robot,pfx,p,mA,ld,sL,sW,sH)
cl=ld(p,1); fl=ld(p,2); tl=ld(p,3);
fw=ld(p,4); fh=ld(p,5); tw=ld(p,6); th=ld(p,7);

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
for s=[-1 1], addVisual(tb,'Box',[.015 .003 .008],trvec2tform([fo+.018 s*.005 -th*.6])*eul2tform([0 deg2rad(15) 0],'ZYX')); end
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