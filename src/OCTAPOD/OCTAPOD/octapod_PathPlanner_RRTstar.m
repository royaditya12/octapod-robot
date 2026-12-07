function octapod_PathPlanner_RRTstar()

    % Add frontend folder to path (UI builders + rendering helpers)
    addpath(fullfile(fileparts(mfilename('fullpath')), 'frontend'));

    %% ═══════════════════════════════════════════════════════
    %  INITIALIZATION — load shared modules
    %% ═══════════════════════════════════════════════════════
    utils  = octapod_utils();           % collision, FK, gait, distances
    render = octapod_rendering();       % shared 3D visualization helpers
    robot  = utils.buildOctapodRobot(); % 30-DOF rigid body tree
    q_home = homeConfiguration(robot);  % default joint angles (24×1 column)

    %% ═══════════════════════════════════════════════════════
    %  PLANNER STATE — mutable variables shared across callbacks
    %% ═══════════════════════════════════════════════════════
    obstacles  = struct('type',{},'center',{},'params',{});  % obstacle list
    startCfg   = [0 0 0 0 0 0];       % start SE(3) config
    goalCfg    = [0.60 0 0 0 0 0];    % goal  SE(3) config

    % RRT* tree arrays (grow dynamically; MATLAB amortises reallocation)
    rrtNodes   = [];    % Nx6 — tree node configurations
    rrtParents = [];    % Nx1 — parent index for each node (0 = root)
    rrtCosts   = [];    % Nx1 — cost-to-come for each node
    rrtPath    = [];    % Mx6 — current best path (start → goal)
    bestCost   = inf;   % scalar — best path cost found so far
    costHistory = [];   % Kx2  — [globalIter, bestCost] for convergence plot

    % Control flags
    stopFlag   = false;
    isPlanning = false;
    isAnimating = false;
    totalItersDone = 0;  % global iteration counter (persists across "Continue")

    %% ═══════════════════════════════════════════════════════
    %  DEFAULT PLANNER PARAMETERS
    %% ═══════════════════════════════════════════════════════
    stepSize = 0.05;    % max distance per tree extension step
    maxIter  = 3000;    % default iteration count
    goalBias = 0.12;    % probability of sampling the goal directly
    goalTol  = 0.06;    % goal region radius
    rewireR  = 0.15;    % rewire neighbor search radius (tunable via slider)

    % Workspace bounds for SE(3) sampling [x y z Yaw Pitch Roll]
    ws_lo = [-0.30 -0.50 -0.10 -20 -15 -90];
    ws_hi = [ 1.00  0.50  0.20  20  15  90];

    %% ═══════════════════════════════════════════════════════
    %  THEME COLORS — white/light theme palette
    %% ═══════════════════════════════════════════════════════
    GRN  = [0.10 0.70 0.40];
    RED  = [0.85 0.20 0.20];
    ORG  = [0.90 0.50 0.10];
    DIM  = [0.45 0.48 0.55];
    GOLD = [0.85 0.65 0.05];
    CYAN = [0.10 0.55 0.70];
    LIME = [0.35 0.70 0.15];

    % Pack colors for rendering module
    renderColors = struct('GRN',GRN, 'RED',RED, 'GOLD',GOLD);

    %% ═══════════════════════════════════════════════════════
    %  BUILD UI — delegate all layout to the UI factory
    %% ═══════════════════════════════════════════════════════
    callbacks = struct( ...
        'closeFig',        @closeFig, ...
        'addObstacleCB',   @addObstacleCB, ...
        'deleteObstacleCB',@deleteObstacleCB, ...
        'clearObstaclesCB',@clearObstaclesCB, ...
        'startSldCB',      @startSldCB, ...
        'goalSldCB',       @goalSldCB, ...
        'planPathCB',      @planPathCB, ...
        'doStop',          @(~,~)doStop(), ...
        'continueCB',      @continueCB, ...
        'resetCB',         @resetCB, ...
        'animateWalkCB',   @animateWalkCB);

    ui = create_PathPlanner_UI(callbacks, startCfg, goalCfg, stepSize, maxIter, goalBias, rewireR);

    % Unpack UI handles referenced in callbacks
    fig = ui.fig;  axR = ui.axR;  axCost = ui.axCost;
    obsTypePop = ui.obsTypePop;  obsXEdit = ui.obsXEdit;  obsYEdit = ui.obsYEdit;
    obsZEdit = ui.obsZEdit;  obsSxEdit = ui.obsSxEdit;  obsSyEdit = ui.obsSyEdit;
    obsSzEdit = ui.obsSzEdit;  obsListBox = ui.obsListBox;
    startSld = ui.startSld;  goalSld = ui.goalSld;
    startValH = ui.startValH;  goalValH = ui.goalValH;
    stepSld = ui.stepSld;  iterSld = ui.iterSld;
    biasSld = ui.biasSld;  rewireSld = ui.rewireSld;
    showTreeChk = ui.showTreeChk;  animSpeedSld = ui.animSpeedSld;
    statusTxt = ui.statusTxt;  progFG = ui.progFG;  statsTxt = ui.statsTxt;

    % Draw the initial 3D scene
    renderScene();

    %% ═══════════════════════════════════════════════════════
    %  OBSTACLE EDITOR CALLBACKS
    %% ═══════════════════════════════════════════════════════
    function addObstacleCB(~,~)
        % Parse obstacle type and parameters from UI fields
        types = {'box','sphere','cylinder'};
        tp = types{obsTypePop.Value};
        cx = str2double(obsXEdit.String);
        cy = str2double(obsYEdit.String);
        cz = str2double(obsZEdit.String);
        sx = str2double(obsSxEdit.String);
        sy = str2double(obsSyEdit.String);
        sz = str2double(obsSzEdit.String);
        if any(isnan([cx cy cz sx]))
            statusTxt.String = '⚠ Invalid params';
            statusTxt.ForegroundColor = RED; return;
        end
        obs.type = tp;  obs.center = [cx cy cz];
        switch tp
            case 'box',      obs.params = [sx sy sz];
            case 'sphere',   obs.params = sx;
            case 'cylinder', obs.params = [sx sy];
        end
        obstacles(end+1) = obs;
        updateObsList();  renderScene();
        statusTxt.String = sprintf('✓ Added %s', tp);
        statusTxt.ForegroundColor = GRN;
    end

    function deleteObstacleCB(~,~)
        idx = obsListBox.Value;
        if idx > 0 && idx <= numel(obstacles)
            obstacles(idx) = [];
            updateObsList();  renderScene();
        end
    end

    function clearObstaclesCB(~,~)
        obstacles = struct('type',{},'center',{},'params',{});
        updateObsList();
        rrtNodes=[]; rrtParents=[]; rrtCosts=[]; rrtPath=[]; costHistory=[];
        totalItersDone = 0;
        cla(axCost);  renderScene();
        statusTxt.String = 'Cleared';  statusTxt.ForegroundColor = DIM;
    end

    function updateObsList()
        strs = cell(numel(obstacles), 1);
        for k = 1:numel(obstacles)
            o = obstacles(k);
            strs{k} = sprintf('#%d %s @[%.2f,%.2f,%.2f]', k, o.type, o.center);
        end
        obsListBox.String = strs;
        obsListBox.Value = min(obsListBox.Value, max(1, numel(strs)));
    end

    %% ═══════════════════════════════════════════════════════
    %  START / GOAL SLIDER CALLBACKS
    %% ═══════════════════════════════════════════════════════
    function startSldCB(src,~)
        i = str2double(src.Tag(2:end));
        startCfg(i) = src.Value;
        startValH(i).String = sprintf('%.2f', src.Value);
        renderScene();
    end

    function goalSldCB(src,~)
        i = str2double(src.Tag(2:end));
        goalCfg(i) = src.Value;
        goalValH(i).String = sprintf('%.2f', src.Value);
        renderScene();
    end

    %% ═══════════════════════════════════════════════════════
    %  CONTROL CALLBACKS — stop, reset, continue
    %% ═══════════════════════════════════════════════════════
    function doStop()
        stopFlag = true;
        statusTxt.String = '■ Stopped';
        statusTxt.ForegroundColor = RED;
    end

    function resetCB(~,~)
        stopFlag = true;
        rrtNodes=[]; rrtParents=[]; rrtCosts=[]; rrtPath=[];
        costHistory=[]; bestCost=inf; totalItersDone=0;
        cla(axCost); progFG.Position(3) = 0.001;
        statsTxt.String = 'Nodes: 0  |  Cost: —  |  Rewires: 0';
        statusTxt.String = 'Reset';  statusTxt.ForegroundColor = DIM;
        renderScene();
    end

    function continueCB(~,~)
        if isempty(rrtNodes)
            statusTxt.String = '⚠ Run PLAN first';
            statusTxt.ForegroundColor = RED; return;
        end
        runRRTstar(round(iterSld.Value), true);
    end

    %% ═══════════════════════════════════════════════════════
    %  RRT* PLANNING ENGINE
    %% ═══════════════════════════════════════════════════════
    function planPathCB(~,~)
        if isPlanning, return; end
        % Fresh planning run — reset tree
        rrtNodes=[]; rrtParents=[]; rrtCosts=[]; rrtPath=[];
        costHistory=[]; bestCost=inf; totalItersDone=0;
        cla(axCost);
        rrtNodes = startCfg;  rrtParents = 0;  rrtCosts = 0;
        runRRTstar(round(iterSld.Value), false);
    end

    function runRRTstar(nIter, isContinuation)
        isPlanning = true;  stopFlag = false;

        % Read current slider values
        stepSize = stepSld.Value;
        goalBias = biasSld.Value;
        goalTol  = 0.06;
        rewireR  = rewireSld.Value;
        showTree = showTreeChk.Value;
        totalRewires = 0;

        % ── Pre-compute swept body spheres for collision checking ──
        % Sample 4 gait phases to capjture full leg sweep volume
        bodySpheresBase = [];
        for ph = 0:0.25:0.75
            q_gait = utils.generateGaitAngles(ph, q_home);
            sphs = utils.getBodySpheres(robot, q_gait);
            bodySpheresBase = [bodySpheresBase; sphs(2:end,:)]; %#ok<AGROW>
        end
        bodySpheresBase = [sphs(1,:); bodySpheresBase]; % chassis sphere once

        % ── Validate start/goal are collision-free ──
        if ~isContinuation
            if utils.fastCollision(startCfg, bodySpheresBase, obstacles)
                statusTxt.String = '⚠ Start in collision!';
                statusTxt.ForegroundColor = RED; isPlanning = false; return;
            end
            if utils.fastCollision(goalCfg, bodySpheresBase, obstacles)
                statusTxt.String = '⚠ Goal in collision!';
                statusTxt.ForegroundColor = RED; isPlanning = false; return;
            end
        end

        % ── Initial scene render + create persistent viz handles ──
        renderScene();
        hTree    = plot3(axR, nan, nan, nan, '-', 'Color', [CYAN 0.25], 'LineWidth', 0.5);
        hPathViz = plot3(axR, nan, nan, nan, '-', 'Color', GOLD, 'LineWidth', 3);
        hNewNode = plot3(axR, nan, nan, nan, 'o', 'MarkerSize', 5, ...
            'MarkerFaceColor', LIME, 'MarkerEdgeColor', 'none');
        hCostLine = plot(axCost, nan, nan, '-o', 'Color', GOLD, 'LineWidth', 2, ...
            'MarkerSize', 4, 'MarkerFaceColor', GOLD);

        vizInterval = max(1, floor(nIter/150));
        statusTxt.String = 'RRT* planning...';
        statusTxt.ForegroundColor = ORG;

        % Distance weights from shared utils
        wXYZ = utils.distWXYZ;
        wRot = utils.distWRot;
        cspaceDim = 6;
        maxNearNeighbors = 40;

        %% ── MAIN RRT* LOOP ──
        for iter = 1:nIter
            if stopFlag, break; end
            globalIter = totalItersDone + iter;

            % (1) SAMPLE — goal-biased random configuration
            if rand < goalBias
                qRand = goalCfg;
            else
                qRand = utils.sampleRandomConfig(ws_lo, ws_hi);
            end

            % (2) NEAREST — vectorized weighted distance to all tree nodes
            nN = size(rrtNodes, 1);
            diffAll = rrtNodes - qRand;
            wdAll   = diffAll(:,1:3) .* wXYZ;
            dists   = sqrt(sum(wdAll.^2, 2)) + sqrt(sum(diffAll(:,4:6).^2, 2)) * wRot;
            [~, nearIdx] = min(dists);
            qNear = rrtNodes(nearIdx,:);

            % (3) STEER — move from nearest toward sample by stepSize
            d = utils.configDistance(qNear, qRand);
            if d < 1e-6, continue; end
            if d > stepSize
                t = stepSize / d;
                qNew = qNear;
                qNew(1:3) = qNear(1:3) + t*(qRand(1:3) - qNear(1:3));
                diffAng = qRand(4:6) - qNear(4:6);
                diffAng = mod(diffAng + 180, 360) - 180; % angular wrap-around
                qNew(4:6) = mod(qNear(4:6) + t*diffAng + 180, 360) - 180;
            else
                qNew = qRand;
            end

            % (4) EDGE COLLISION CHECK — interpolate qNear → qNew
            nCheck = max(3, ceil(utils.configDistance(qNear, qNew) / 0.015));
            edgeFree = true;
            for ci = 1:nCheck
                t2 = (ci-1) / (nCheck-1);
                qC = qNear + t2*(qNew - qNear);
                if utils.fastCollision(qC, bodySpheresBase, obstacles)
                    edgeFree = false; break;
                end
            end
            if ~edgeFree, continue; end

            % (5) NEAR NEIGHBORS — adaptive RRT* radius
            %     r_n = gamma * (log(n)/n)^(1/d), capped at [stepSize*0.8, rewireR]
            if nN > 1
                lensXYZ = ws_hi(1:3) - ws_lo(1:3);
                lensRot = (ws_hi(4:6) - ws_lo(4:6)) * wRot;
                vol = prod(lensXYZ) * prod(lensRot);
                zeta_d = (pi^3) / 6;   % volume of 6D unit ball
                gammaRRT = 2 * (1 + 1/cspaceDim)^(1/cspaceDim) * (vol/zeta_d)^(1/cspaceDim);
                rrtStarR = gammaRRT * (log(nN+1)/(nN+1))^(1/cspaceDim);
                adaptiveR = min(rewireR, max(rrtStarR, stepSize * 0.8));
            else
                adaptiveR = rewireR;
            end

            diffNew  = rrtNodes - qNew;
            wdNew    = diffNew(:,1:3) .* wXYZ;
            nearDists = sqrt(sum(wdNew.^2, 2)) + sqrt(sum(diffNew(:,4:6).^2, 2)) * wRot;
            nearIdxs = find(nearDists < adaptiveR);

            % Cap neighbor count to avoid per-iteration blowup
            if numel(nearIdxs) > maxNearNeighbors
                [~, sortOrder] = sort(nearDists(nearIdxs));
                nearIdxs = nearIdxs(sortOrder(1:maxNearNeighbors));
            end

            % (6) CHOOSE BEST PARENT among near neighbors
            bestParent  = nearIdx;
            bestNewCost = rrtCosts(nearIdx) + utils.configDistance(qNear, qNew);

            for ki = 1:numel(nearIdxs)
                ni2 = nearIdxs(ki);
                candidateCost = rrtCosts(ni2) + utils.configDistance(rrtNodes(ni2,:), qNew);
                if candidateCost < bestNewCost
                    % Verify collision-free edge to candidate parent
                    nC2 = max(3, ceil(utils.configDistance(rrtNodes(ni2,:), qNew) / 0.015));
                    ef2 = true;
                    for ci2 = 1:nC2
                        t3 = (ci2-1) / (nC2-1);
                        qC2 = rrtNodes(ni2,:) + t3*(qNew - rrtNodes(ni2,:));
                        if utils.fastCollision(qC2, bodySpheresBase, obstacles)
                            ef2 = false; break;
                        end
                    end
                    if ef2, bestParent = ni2; bestNewCost = candidateCost; end
                end
            end

            % Add new node to tree
            newIdx = nN + 1;
            rrtNodes(newIdx,:) = qNew;
            rrtParents(newIdx) = bestParent;
            rrtCosts(newIdx)   = bestNewCost;

            % (7) REWIRE — check if routing through qNew is cheaper
            for ki = 1:numel(nearIdxs)
                ni3 = nearIdxs(ki);
                if ni3 == bestParent, continue; end
                rewireCost = bestNewCost + utils.configDistance(qNew, rrtNodes(ni3,:));
                if rewireCost < rrtCosts(ni3)
                    nC3 = max(3, ceil(utils.configDistance(qNew, rrtNodes(ni3,:)) / 0.015));
                    ef3 = true;
                    for ci3 = 1:nC3
                        t4 = (ci3-1) / (nC3-1);
                        qC3 = qNew + t4*(rrtNodes(ni3,:) - qNew);
                        if utils.fastCollision(qC3, bodySpheresBase, obstacles)
                            ef3 = false; break;
                        end
                    end
                    if ef3
                        rrtParents(ni3) = newIdx;
                        rrtCosts(ni3) = rewireCost;
                        totalRewires = totalRewires + 1;
                        % Propagate cost improvement to all descendants
                        propagateCostIterative(ni3, globalIter);
                    end
                end
            end

            % (8) CHECK GOAL — update best path if qNew is within tolerance
            if utils.configDistance(qNew, goalCfg) <= goalTol
                pathCost = bestNewCost + utils.configDistance(qNew, goalCfg);
                if pathCost < bestCost
                    bestCost = pathCost;
                    rrtPath = goalCfg;
                    pidx = newIdx;
                    while pidx > 0
                        rrtPath = [rrtNodes(pidx,:); rrtPath]; %#ok<AGROW>
                        pidx = rrtParents(pidx);
                    end
                    costHistory(end+1,:) = [globalIter bestCost];
                end
            end

            % Progress bar
            progFG.Position(3) = max(0.001, iter/nIter);

            % ── Live visualization update via persistent handles ──
            if mod(iter, vizInterval) == 0
                nCur = size(rrtNodes, 1);

                % 3D tree + path overlay (only when "Show Tree" is checked)
                if showTree
                    validIdx = find(rrtParents(1:nCur) > 0);
                    if ~isempty(validIdx)
                        p1 = rrtNodes(rrtParents(validIdx),:);
                        p2 = rrtNodes(validIdx,:);
                        edgeX = reshape([p1(:,1)'; p2(:,1)'; nan(1,numel(validIdx))], [], 1);
                        edgeY = reshape([p1(:,2)'; p2(:,2)'; nan(1,numel(validIdx))], [], 1);
                        edgeZ = reshape([p1(:,3)'; p2(:,3)'; nan(1,numel(validIdx))], [], 1);
                        set(hTree, 'XData', edgeX, 'YData', edgeY, 'ZData', edgeZ);
                    end
                    if ~isempty(rrtPath)
                        set(hPathViz, 'XData', rrtPath(:,1), 'YData', rrtPath(:,2), 'ZData', rrtPath(:,3));
                    end
                    set(hNewNode, 'XData', qNew(1), 'YData', qNew(2), 'ZData', qNew(3));
                end

                % Cost convergence graph + status (always update)
                if ~isempty(costHistory)
                    set(hCostLine, 'XData', costHistory(:,1), 'YData', costHistory(:,2));
                    title(axCost, sprintf('Cost Convergence  |  Best: %.4f', bestCost), ...
                        'Color', [0.10 0.20 0.50], 'FontSize', 10);
                end
                statusTxt.String = sprintf('RRT* ... %d nodes | Rewires: %d | Best: %.3f', nCur, totalRewires, bestCost);
                statsTxt.String  = sprintf('Nodes: %d  |  Cost: %.4f  |  Rewires: %d', nCur, bestCost, totalRewires);
                drawnow limitrate;
            end
        end  % end main RRT* loop

        % Advance global iteration counter for "Continue" sessions
        totalItersDone = totalItersDone + iter;

        %% ── POST-PLANNING: smooth path & final render ──
        if ~isempty(rrtPath)
            statusTxt.String = 'Smoothing path...';
            statusTxt.ForegroundColor = ORG;  drawnow limitrate;
            rrtPath = fastSmoothPath(rrtPath, bodySpheresBase, obstacles, 80);
            statusTxt.String = sprintf('✓ Path: %d pts, cost=%.3f, rewires=%d', ...
                size(rrtPath,1), bestCost, totalRewires);
            statusTxt.ForegroundColor = GRN;
        else
            statusTxt.String = sprintf('✕ No path after %d iters', nIter);
            statusTxt.ForegroundColor = RED;
        end

        progFG.Position(3) = 1.0;
        statsTxt.String = sprintf('Nodes: %d  |  Cost: %.4f  |  Rewires: %d', ...
            size(rrtNodes,1), bestCost, totalRewires);

        % Final clean scene with static tree overlay
        renderScene();
        delete(findobj(axR, 'Tag', 'StaticTree'));

        nCur = size(rrtNodes, 1);
        if showTree && nCur > 1
            validIdx = find(rrtParents(1:nCur) > 0);
            if ~isempty(validIdx)
                p1 = rrtNodes(rrtParents(validIdx),:);
                p2 = rrtNodes(validIdx,:);
                edgeX = reshape([p1(:,1)'; p2(:,1)'; nan(1,numel(validIdx))], [], 1);
                edgeY = reshape([p1(:,2)'; p2(:,2)'; nan(1,numel(validIdx))], [], 1);
                edgeZ = reshape([p1(:,3)'; p2(:,3)'; nan(1,numel(validIdx))], [], 1);
                plot3(axR, edgeX, edgeY, edgeZ, '-', 'Color', [CYAN 0.18], 'LineWidth', 0.4, 'Tag', 'StaticTree');
            end
        end
        if ~isempty(rrtPath)
            plot3(axR, rrtPath(:,1), rrtPath(:,2), rrtPath(:,3), '-', 'Color', GOLD, 'LineWidth', 3.5);
            plot3(axR, rrtPath(:,1), rrtPath(:,2), rrtPath(:,3), 'o', ...
                'MarkerSize', 4, 'MarkerFaceColor', GOLD, 'MarkerEdgeColor', [0.4 0.3 0]);
        end

        % Final cost convergence plot
        if ~isempty(costHistory)
            cla(axCost);
            plot(axCost, costHistory(:,1), costHistory(:,2), '-o', 'Color', GOLD, 'LineWidth', 2, ...
                'MarkerSize', 4, 'MarkerFaceColor', GOLD);
            xlabel(axCost, 'Iteration', 'Color', DIM);
            ylabel(axCost, 'Best Cost', 'Color', DIM);
            title(axCost, sprintf('Cost Convergence  |  Best: %.4f', bestCost), ...
                'Color', [0.10 0.20 0.50], 'FontSize', 10);
            set(axCost, 'Color', [0.97 0.97 0.98], 'XColor', DIM, 'YColor', DIM, ...
                'GridColor', [0.80 0.82 0.85]);
            grid(axCost, 'on');
        end

        drawnow;
        isPlanning = false;
    end

    %% ═══════════════════════════════════════════════════════
    %  ITERATIVE COST PROPAGATION (BFS)
    %  When a node is rewired, all its descendants need updated costs.
    %  Uses a queue instead of recursion to avoid stack overflow on
    %  deep trees (can exceed 500+ depth in large trees).
    %% ═══════════════════════════════════════════════════════
    function propagateCostIterative(startNode, globIter)
        queue = zeros(1, 1000);
        qHead = 1;  qTail = 1;
        queue(qTail) = startNode;  qTail = qTail + 1;

        while qHead < qTail
            nodeIdx = queue(qHead);  qHead = qHead + 1;

            % Check if this node is within goal tolerance (may improve best path)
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

            % Propagate to children
            children = find(rrtParents == nodeIdx);
            for ci = 1:numel(children)
                ch = children(ci);
                newCost = rrtCosts(nodeIdx) + utils.configDistance(rrtNodes(nodeIdx,:), rrtNodes(ch,:));
                if newCost < rrtCosts(ch)
                    rrtCosts(ch) = newCost;
                    if qTail > length(queue)
                        queue = [queue, zeros(1, 1000)]; %#ok<AGROW>
                    end
                    queue(qTail) = ch;  qTail = qTail + 1;
                end
            end
        end
    end

    %% ═══════════════════════════════════════════════════════
    %  FAST PATH SMOOTHER — random shortcutting
    %  Tries to replace multi-hop segments with direct shortcuts.
    %  Uses pre-computed body spheres + fastCollision for ~100x speed
    %  over FK-based utils.smoothPath.
    %% ═══════════════════════════════════════════════════════
    function smoothed = fastSmoothPath(path, spheresBase, obs, maxIt)
        smoothed = path;
        n = size(smoothed, 1);
        if n <= 2, return; end

        maxSkip = 8;   % max waypoints to jump per attempt
        nCheck  = 6;   % collision sample points along shortcut

        for it = 1:maxIt
            n = size(smoothed, 1);
            if n <= 2, break; end

            i = randi(n-2);
            skip = randi(min(maxSkip, n-i));
            j = min(i + skip + 1, n);

            % Check shortcut segment for collisions
            free = true;
            for k = 1:nCheck
                t = (k-1) / max(1, nCheck-1);
                qMid = smoothed(i,:) + t*(smoothed(j,:) - smoothed(i,:));
                if utils.fastCollision(qMid, spheresBase, obs)
                    free = false; break;
                end
            end
            if free
                smoothed = [smoothed(1:i,:); smoothed(j:end,:)];
            end
        end
    end

    %% ═══════════════════════════════════════════════════════
    %  WALKING ANIMATION
    %
    %  Pipeline:
    %    1. Densify path  — resample at fixed spatial step so the robot
    %       moves the same distance per frame regardless of waypoint spacing
    %    2. Render static scene once — obstacles, ground, path preview
    %    3. Frame loop    — show(robot) with gait angles, move via hgtransform,
    %       update traversed-path overlay and position marker
    %    4. Frame pacing  — enforce 30 fps ceiling with pause()
    %% ═══════════════════════════════════════════════════════
    function animateWalkCB(~,~)
        if isempty(rrtPath)
            statusTxt.String = '⚠ No path'; statusTxt.ForegroundColor = RED; return;
        end
        if isAnimating, return; end
        if size(rrtPath,1) < 2
            statusTxt.String = '⚠ Path too short to animate'; statusTxt.ForegroundColor = RED; return;
        end
        isAnimating = true;  stopFlag = false;

        spd = round(animSpeedSld.Value);   % 1 (slow) … 8 (fast)

        % ── Step 1: Densify path to uniform spatial steps ──
        denseStep = 0.006 + (spd-1) * 0.004;   % smaller = smoother
        gaitFreq  = 3.5;                        % gait cycles over entire walk
        animPath  = rrtPath(1,:);
        for k = 2:size(rrtPath,1)
            segDist = utils.configDistance(rrtPath(k-1,:), rrtPath(k,:));
            nSeg = max(2, ceil(segDist / denseStep));
            for m = 1:nSeg
                tm = m / nSeg;
                animPath(end+1,:) = rrtPath(k-1,:) + tm*(rrtPath(k,:) - rrtPath(k-1,:)); %#ok<AGROW>
            end
        end
        totalF = size(animPath, 1);

        statusTxt.String = 'Walking...';
        statusTxt.ForegroundColor = [0.15 0.45 0.85];

        % ── Step 2: Static scene + preserve viewport ──
        initXLim = get(axR,'XLim');  initYLim = get(axR,'YLim');
        initZLim = get(axR,'ZLim');  initView = get(axR,'View');
        renderScene();
        set(axR, 'XLim', initXLim, 'YLim', initYLim, 'ZLim', initZLim);
        view(axR, initView(1), initView(2));

        % Reference path line
        plot3(axR, rrtPath(:,1), rrtPath(:,2), rrtPath(:,3), '-', 'Color', [GOLD 0.5], 'LineWidth', 2);

        % Persistent overlay handles
        hTraversed = plot3(axR, nan, nan, nan, '-', 'Color', [0.10 0.50 0.90], 'LineWidth', 3);
        hMarker    = plot3(axR, nan, nan, nan, 'v', 'MarkerSize', 10, ...
            'MarkerFaceColor', [0.85 0.15 0.15], 'MarkerEdgeColor', 'k');
        hRobotGroup = gobjects(1);  delete(hRobotGroup);

        targetFrameTime = 1/30;   % 30 fps ceiling

        % ── Step 3: Frame loop ──
        for fc = 1:totalF
            if stopFlag, break; end
            cfg   = animPath(fc,:);
            phase = gaitFreq * (fc-1) / max(1, totalF-1);
            tFrameStart = tic;

            % Gait joint angles for this walking phase
            q_g = utils.generateGaitAngles(phase, q_home);

            % Remove previous robot mesh
            if isvalid(hRobotGroup), delete(hRobotGroup); end

            % Render robot at origin, then apply SE(3) transform
            nBefore = numel(axR.Children);
            show(robot, q_g, 'Parent', axR, 'PreservePlot', true, 'Visuals', 'on', 'Frames', 'off');
            robotPatches = axR.Children(1 : numel(axR.Children)-nBefore);

            T = trvec2tform(cfg(1:3)) * eul2tform(deg2rad(cfg(4:6)), 'ZYX');
            hRobotGroup = hgtransform('Parent', axR, 'Matrix', T);
            if ~isempty(robotPatches)
                set(robotPatches, 'Parent', hRobotGroup);
            end

            % Update overlays
            set(hTraversed, 'XData', animPath(1:fc,1), 'YData', animPath(1:fc,2), 'ZData', animPath(1:fc,3));
            set(hMarker, 'XData', cfg(1), 'YData', cfg(2), 'ZData', cfg(3)+0.06);

            title(axR, sprintf('RRT* Walk — [%.2f, %.2f, %.2f]', cfg(1), cfg(2), cfg(3)), ...
                'Color', [0.10 0.20 0.50], 'FontSize', 13);
            progFG.Position(3) = max(0.001, fc/totalF);
            statusTxt.String = sprintf('Walking... %d / %d frames', fc, totalF);

            drawnow;

            % ── Enforce 30 fps frame pacing ──
            elapsed = toc(tFrameStart);
            if elapsed < targetFrameTime
                pause(targetFrameTime - elapsed);
            end
        end

        % Cleanup
        if isvalid(hRobotGroup), delete(hRobotGroup); end
        isAnimating = false;
        if ~stopFlag
            statusTxt.String = '✓ Walk complete!';
            statusTxt.ForegroundColor = GRN;
            progFG.Position(3) = 1;
        end
        renderScene();
    end

    %% ═══════════════════════════════════════════════════════
    %  SCENE RENDERING — delegates to octapod_rendering module
    %% ═══════════════════════════════════════════════════════
    function renderScene()
        render.renderPathPlanner(axR, obstacles, startCfg, goalCfg, ...
            rrtPath, utils, robot, q_home, renderColors);
    end

    function closeFig(~,~), stopFlag=true; pause(0.05); delete(fig); end
end