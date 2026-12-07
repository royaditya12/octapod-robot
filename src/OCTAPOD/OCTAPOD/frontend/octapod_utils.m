% ═══════════════════════════════════════════════════════════════════════
%  OCTAPOD_UTILS — Shared utilities for octapod path planning
%
%  Contains:
%    buildOctapodRobot()       — Build the 30-DOF octapod rigid body tree
%    checkRobotCollision()     — FK-based collision checking vs obstacles
%    sampleRandomConfig()      — Random SE(3) config within bounds
%    interpolateConfigs()      — Linear interpolation between configs
%    generateGaitAngles()      — Gait controller for leg joint angles
%    checkPointInObstacle()    — Point vs obstacle primitive test
%    checkSphereObstacle()     — Sphere vs obstacle primitive test
%    getFootPositions()        — FK to get all 8 foot positions
%    computeBodyLinks()        — Get body link bounding spheres
% ═══════════════════════════════════════════════════════════════════════

function utils = octapod_utils()
    utils.buildOctapodRobot    = @buildOctapodRobot;
    utils.checkRobotCollision  = @checkRobotCollision;
    utils.sampleRandomConfig   = @sampleRandomConfig;
    utils.interpolateConfigs   = @interpolateConfigs;
    utils.generateGaitAngles   = @generateGaitAngles;
    utils.checkPointInObstacle = @checkPointInObstacle;
    utils.checkSphereObstacle  = @checkSphereObstacle;
    utils.getBodySpheres       = @getBodySpheres;
    utils.configDistance       = @configDistance;
    utils.smoothPath           = @smoothPath;
    utils.fastCollision        = @fastCollision;
    
    % Distance metric weights (shared between RRT* and configDistance)
    utils.distWXYZ = [1 1 10];
    utils.distWRot = (pi/180) * 0.1;
end

%% ═══════════════════════════════════════════════════════════════════════
%  BUILD OCTAPOD ROBOT (identical to existing code, single source of truth)
%% ═══════════════════════════════════════════════════════════════════════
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
        addVisual(ch,'Box',[0.025 0.025 cH*1.01], ...
            trvec2tform([cx*cL*0.44,cy*cW*0.44,0])*eul2tform([pi/4 0 0],'ZYX'));
    end; end
    for cy=[-1 1]
        addVisual(ch,'Box',[cL*0.85 0.006 0.008], ...
            trvec2tform([0,cy*(cW/2-.003),-(cH/2+.004)]));
    end
    for mx=linspace(-cL*0.3,cL*0.3,4), for my=[-cW*0.25 cW*0.25]
        addVisual(ch,'Cylinder',[0.003 0.002],trvec2tform([mx,my,cH/2]));
    end; end
    robot.BaseName='base'; addBody(robot,ch,'base');

    fxB(robot,'control_unit','chassis',trvec2tform([cL*.18,0,cH/2+.015]), ...
        {{'Box',[.055 .042 .030],eye(4)}, ...
         {'Cylinder',[.003 .012],trvec2tform([.016 0 .021])}, ...
         {'Cylinder',[.003 .012],trvec2tform([-.011 0 .021])}});
    fxB(robot,'power_source','chassis',trvec2tform([-cL*.18,0,cH/2+.015]), ...
        {{'Box',[.055 .042 .030],eye(4)}, ...
         {'Box',[.010 .020 .006],trvec2tform([-.025 0 .003])}});

    for k=1:8
        p=pM(k); pfx=sprintf('leg%d',k);
        fxB(robot,[pfx '_bracket'],'chassis', ...
            trvec2tform([(cL/2-.015)*cos(mA(k)),(cW/2-.010)*sin(mA(k)),-cH*.25]), ...
            {{'Box',[.018 .024 .016],eye(4)}});
        buildLeg(robot,pfx,p,mA(k),legDims,sL,sW,sH);
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  COLLISION CHECKING — robot configuration vs obstacles
%% ═══════════════════════════════════════════════════════════════════════
function col = checkRobotCollision(robot, basePose, q_joints, obstacles)
% basePose: [x y z Yaw Pitch Roll] in world frame (ZYX Euler)
% q_joints: 24x1 joint angles (radians)
% obstacles: struct array with fields: type, center, params
%   type='box':      params = [sx sy sz]
%   type='sphere':   params = radius
%   type='cylinder': params = [radius height]
    col = false;
    if isempty(obstacles), return; end

    % Get body-frame bounding spheres from FK
    spheres = getBodySpheres(robot, q_joints);

    % Transform to world frame
    T_base = trvec2tform(basePose(1:3)) * eul2tform(deg2rad(basePose(4:6)),'ZYX');
    R = T_base(1:3,1:3);
    t = T_base(1:3,4);

    for s = 1:size(spheres,1)
        center_world = (R * spheres(s,1:3)' + t)';
        radius = spheres(s,4);
        for oi = 1:numel(obstacles)
            if checkSphereObstacle(center_world, radius, obstacles(oi))
                col = true;
                return;
            end
        end
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  GET BODY BOUNDING SPHERES — approximate each link as a sphere
%% ═══════════════════════════════════════════════════════════════════════
function spheres = getBodySpheres(robot, q_joints)
% Returns Nx4 matrix: [cx cy cz radius] for each link sphere
% Approximates the chassis and each leg link as a bounding sphere
    spheres = zeros(25, 4); % chassis + 8 legs * 3 links
    idx = 1;

    % Chassis bounding sphere (at origin, radius covers the box)
    spheres(idx,:) = [0, 0, 0, 0.15];
    idx = idx + 1;

    % For each leg, get transform of each link and approximate
    for lg = 1:8
        for seg = 1:3
            linkName = sprintf('leg%d_%s_link', lg, getLinkSeg(seg));
            try
                T = getTransform(robot, q_joints, linkName);
                pos = T(1:3,4)';
                % Approximate link radius based on segment
                if seg == 1 % coxa
                    r = 0.035;
                elseif seg == 2 % femur
                    r = 0.065;
                else % tibia
                    r = 0.070;
                end
                spheres(idx,:) = [pos, r];
            catch
                spheres(idx,:) = [0 0 0 0.01];
            end
            idx = idx + 1;
        end
    end
end

function s = getLinkSeg(seg)
    segs = {'coxa','femur','tibia'};
    s = segs{seg};
end

%% ═══════════════════════════════════════════════════════════════════════
%  SPHERE VS OBSTACLE COLLISION
%% ═══════════════════════════════════════════════════════════════════════
function col = checkSphereObstacle(center, radius, obs)
    switch obs.type
        case 'box'
            % Closest point on AABB to sphere center
            half = obs.params / 2;
            lo = obs.center - half;
            hi = obs.center + half;
            closest = max(lo, min(center, hi));
            dist = norm(center - closest);
            col = dist <= radius;

        case 'sphere'
            dist = norm(center - obs.center);
            col = dist <= (radius + obs.params);

        case 'cylinder'
            % Axis-aligned cylinder along Z
            r_cyl = obs.params(1);
            h_cyl = obs.params(2);
            % Horizontal distance
            dx = center(1) - obs.center(1);
            dy = center(2) - obs.center(2);
            dist_xy = sqrt(dx^2 + dy^2);
            % Vertical check
            z_lo = obs.center(3) - h_cyl/2;
            z_hi = obs.center(3) + h_cyl/2;
            in_z = center(3) >= (z_lo - radius) && center(3) <= (z_hi + radius);
            in_r = dist_xy <= (r_cyl + radius);
            col = in_z && in_r;

        otherwise
            col = false;
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  POINT VS OBSTACLE CHECK
%% ═══════════════════════════════════════════════════════════════════════
function col = checkPointInObstacle(point, obs)
    col = checkSphereObstacle(point, 0, obs);
end

%% ═══════════════════════════════════════════════════════════════════════
%  RANDOM CONFIGURATION SAMPLER
%% ═══════════════════════════════════════════════════════════════════════
function cfg = sampleRandomConfig(bounds_lo, bounds_hi)
% bounds_lo, bounds_hi: 1x6 vectors [x y z Yaw Pitch Roll] (ZYX Euler)
    cfg = bounds_lo + rand(1,6) .* (bounds_hi - bounds_lo);
end

%% ═══════════════════════════════════════════════════════════════════════
%  INTERPOLATE BETWEEN CONFIGURATIONS
%% ═══════════════════════════════════════════════════════════════════════
function configs = interpolateConfigs(c1, c2, nSteps)
% Linearly interpolate from c1 to c2 in nSteps
    configs = zeros(nSteps, numel(c1));
    for i = 1:nSteps
        t = (i-1) / max(1, nSteps-1);
        configs(i,:) = c1 + t * (c2 - c1);
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  CONFIGURATION DISTANCE (weighted SE(3))
%% ═══════════════════════════════════════════════════════════════════════
function d = configDistance(c1, c2)
% c1, c2 are 1x6: [x y z Yaw Pitch Roll] (ZYX Euler)
% Weighted: translation in metres, rotation in degrees
    
    u = octapod_utils(); % Load shared weights
    dx = (c1(1) - c2(1)) * u.distWXYZ(1);
    dy = (c1(2) - c2(2)) * u.distWXYZ(2);
    dz = (c1(3) - c2(3)) * u.distWXYZ(3);
    
    d_trans = sqrt(dx^2 + dy^2 + dz^2);
    
    diffRot = c1(4:6) - c2(4:6);
    diffRot = mod(diffRot + 180, 360) - 180;
    d_rot   = norm(diffRot) * u.distWRot; % scale rotation down
    d = d_trans + d_rot;
end

%% ═══════════════════════════════════════════════════════════════════════
%  GAIT ANGLE GENERATOR — produces 24 joint angles for a walking pose
%% ═══════════════════════════════════════════════════════════════════════
function q_joints = generateGaitAngles(phase, q_home)
% phase: 0..1 (gait cycle phase)
% Returns 24x1 column vector of joint angles (radians)
    groupA   = [1 4 5 8];
    coxaAmp  = 12;
    femurHome = 45;  femurSwA = 20;
    tibiaHome = 75;  tibiaSwA = 18;

    q_joints = q_home;
    for lg = 1:8
        base = (lg-1)*3;
        phi = (~ismember(lg, groupA)) * pi;
        gp = mod(phase*2*pi + phi, 2*pi) / (2*pi);

        if gp < 0.5
            sf = gp / 0.5;
            cDeg = coxaAmp * (2*sf - 1);
            fDeg = femurHome + femurSwA * sin(pi * sf);
            tDeg = tibiaHome - tibiaSwA * 0.5 * sin(pi * sf);
        else
            sf = (gp - 0.5) / 0.5;
            cDeg = coxaAmp * (1 - 2*sf);
            fDeg = femurHome;
            tDeg = tibiaHome;
        end

        q_joints(base+1) = deg2rad(cDeg);
        q_joints(base+2) = deg2rad(fDeg);
        q_joints(base+3) = deg2rad(tDeg);
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  PATH SMOOTHING — shortcutting
%% ═══════════════════════════════════════════════════════════════════════
function smoothed = smoothPath(path, robot, q_home, obstacles, maxIter)
% path: Nx6 matrix of SE(3) waypoints
% Attempts random shortcutting to smooth the path
    if nargin < 5, maxIter = 50; end
    smoothed = path;
    n = size(smoothed, 1);
    if n <= 2, return; end

    for iter = 1:maxIter
        n = size(smoothed, 1);
        if n <= 2, break; end
        i = randi(n-2);
        j = i + randi(min(n-i, 5)) + 1;
        if j > n, j = n; end

        % Check if shortcut is collision-free
        nCheck = max(3, ceil(norm(smoothed(i,:)-smoothed(j,:)) / 0.02));
        seg = interpolateConfigs(smoothed(i,:), smoothed(j,:), nCheck);
        free = true;
        for k = 1:nCheck
            q_gait = generateGaitAngles(0, q_home);
            if checkRobotCollision(robot, seg(k,:), q_gait, obstacles)
                free = false; break;
            end
        end
        if free
            smoothed = [smoothed(1:i,:); smoothed(j:end,:)];
        end
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  FAST COLLISION CHECK — sphere-obstacle test for a given SE(3) config
%  Used by RRT* planner and rendering module for quick swept-body checks.
%  Parameters:
%    cfg          — 1×6 SE(3) config [x y z Yaw Pitch Roll]
%    spheresBase  — Nx4 body bounding spheres in body frame [cx cy cz r]
%    obstacles    — struct array with .type, .center, .params
%  Returns:
%    col — true if any body sphere intersects any obstacle
%% ═══════════════════════════════════════════════════════════════════════
function col = fastCollision(cfg, spheresBase, obstacles)
    col = false;
    if isempty(obstacles), return; end

    % Transform body-frame spheres to world frame using the SE(3) config
    T = trvec2tform(cfg(1:3)) * eul2tform(deg2rad(cfg(4:6)), 'ZYX');
    R = T(1:3,1:3);  t = T(1:3,4);
    centers = (R * spheresBase(:,1:3)' + t)';

    % Test every sphere against every obstacle
    for s = 1:size(centers,1)
        for oi = 1:numel(obstacles)
            if checkSphereObstacle(centers(s,:), spheresBase(s,4), obstacles(oi))
                col = true; return;
            end
        end
    end
end

%% ═══════════════════════════════════════════════════════════════════════
%  INTERNAL HELPERS — robot building
%% ═══════════════════════════════════════════════════════════════════════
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

function b = revB(bn,jn,ax,lims,home,T)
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
