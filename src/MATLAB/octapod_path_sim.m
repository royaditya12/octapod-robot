% %% OCTAPOD_PATH_SIM  Path navigation simulation with end-effector tracing.
% %
% %   Simulates the octapod spider robot walking along a smooth S-curve path.
% %   Traces the 3-D trajectory of every foot tip (end effector) in real time.
% %
% %   Layout:
% %     Left          : 3-D view  - robot walking with coloured foot trails
% %     Top-right     : Top-down navigation map with progress
% %     Bottom-right  : End-effector trajectory detail view with legend
% %
% %   Requires: Robotics System Toolbox
% %             buildOctapodRobot.m, colorizeSpider.m
% %
% %   Date : 2026-03-04
% 
% clear; clc; close all;
% fprintf('=== Octapod Path Navigation Simulation ===\n\n');
% 
% %% ==================== 1. BUILD MODEL ====================
% robot  = buildOctapodRobot();
% q_home = homeConfiguration(robot);
% numQ   = numel(q_home);
% 
% %% ==================== 2. NAVIGATION PATH ====================
% % Smooth S-curve in the XY ground plane
% nPts   = 200;                              % total time-steps
% sPar   = linspace(0, 1, nPts);
% 
% pathX  = sPar * 0.80;                      % 80 cm forward travel
% pathY  = 0.10 * sin(2*pi * sPar);          % 10 cm lateral sinusoidal weave
% 
% % Heading = tangent direction at each point
% dxds    = gradient(pathX);
% dyds    = gradient(pathY);
% heading = atan2(dyds, dxds);
% 
% %% ==================== 3. FOOT TIP OFFSETS ====================
% % The grip-pad position in each tibia link's local frame.
% % From buildOctapodRobot: grip pad at [footOff+0.024, 0, -tH*0.7]
% %   where footOff = tLen + servoL*0.45
% pairIdx   = [1 1 2 2 3 3 4 4];              % leg -> pair mapping
% tibiaLens = [0.130  0.120  0.110  0.125];    % per pair
% tibiaHts  = [0.012  0.011  0.010  0.011];    % per pair
% servoLen  = 0.026;
% 
% tipOffset = zeros(3, 8);
% for lg = 1:8
%     pI = pairIdx(lg);
%     tipOffset(:, lg) = [ tibiaLens(pI) + servoLen*0.45 + 0.024; ...
%                           0; ...
%                          -tibiaHts(pI) * 0.7 ];
% end
% 
% %% ==================== 4. GAIT PARAMETERS ====================
% % Alternating tetrapod gait
% %   Group A (legs 1,4,5,8) : phase offset = 0
% %   Group B (legs 2,3,6,7) : phase offset = pi
% groupA     = [1 4 5 8];
% gaitFreq   = 3.5;            % gait cycles per path length
% 
% % Joint-angle motion (degrees)
% coxaAmp    = 12;              % coxa yaw amplitude
% femurHome  = 45;   femurSwA = 20;    % femur lift amplitude during swing
% tibiaHome  = 75;   tibiaSwA = 18;    % tibia flex amplitude during swing
% 
% %% ==================== 5. PRECOMPUTE KINEMATICS ====================
% fprintf('Precomputing gait kinematics (%d steps) ... ', nPts);
% allQ       = zeros(numQ, nPts);
% footTrails = nan(nPts, 3, 8);           % (frame, xyz, leg)
% 
% for f = 1:nPts
%     phase = gaitFreq * sPar(f) * 2 * pi;
%     q     = q_home;
% 
%     for lg = 1:8
%         base = (lg - 1) * 3;
%         phi  = (~ismember(lg, groupA)) * pi;         % group phase
%         gp   = mod(phase + phi, 2*pi) / (2*pi);      % normalised 0..1
% 
%         if gp < 0.5
%             % --- Swing phase: foot in air, moving forward ---
%             sf   = gp / 0.5;                                 % 0..1
%             cDeg = coxaAmp  * (2*sf - 1);                    % rear->front
%             fDeg = femurHome + femurSwA * sin(pi * sf);       % lift arc
%             tDeg = tibiaHome - tibiaSwA * 0.5 * sin(pi * sf);% flex
%         else
%             % --- Stance phase: foot on ground, pushing back ---
%             sf   = (gp - 0.5) / 0.5;                         % 0..1
%             cDeg = coxaAmp  * (1 - 2*sf);                    % front->rear
%             fDeg = femurHome;                                 % level
%             tDeg = tibiaHome;
%         end
% 
%         q(base+1) = deg2rad(cDeg);
%         q(base+2) = deg2rad(fDeg);
%         q(base+3) = deg2rad(tDeg);
%     end
%     allQ(:, f) = q;
% 
%     % --- Foot tip positions in world frame ---
%     ch = cos(heading(f));  sh = sin(heading(f));
%     Rz = [ch -sh 0; sh ch 0; 0 0 1];
%     tw = [pathX(f); pathY(f); 0];
% 
%     for lg = 1:8
%         T         = getTransform(robot, q, sprintf('leg%d_tibia_link', lg));
%         footBase  = T(1:3,1:3) * tipOffset(:,lg) + T(1:3,4);
%         footWorld = Rz * footBase + tw;
%         footTrails(f, :, lg) = footWorld';
%     end
% end
% fprintf('done.\n');
% 
% %% ==================== 6. COLOUR PALETTE ====================
% legColors = [ ...
%     0.90 0.15 0.15;    % Leg 1 - red
%     0.95 0.50 0.05;    % Leg 2 - orange
%     0.80 0.78 0.05;    % Leg 3 - gold
%     0.15 0.75 0.20;    % Leg 4 - green
%     0.05 0.65 0.80;    % Leg 5 - cyan
%     0.20 0.30 0.90;    % Leg 6 - blue
%     0.65 0.20 0.85;    % Leg 7 - purple
%     0.90 0.15 0.60 ];  % Leg 8 - magenta
% 
% legNames = arrayfun(@(x) sprintf('Leg %d', x), 1:8, 'UniformOutput', false);
% 
% %% ==================== 7. ANIMATE ====================
% animStep = 3;                                    % render every 3rd frame
% nRender  = numel(1:animStep:nPts);
% fprintf('Animating path navigation (%d rendered frames) ...\n', nRender);
% 
% fig = figure('Name', 'Octapod Path Navigation Simulation', ...
%     'NumberTitle', 'off', 'Color', [0.94 0.94 0.96], ...
%     'Position', [40 40 1500 820]);
% 
% for fi = 1:animStep:nPts
% 
%     clf(fig);
% 
%     %% ----- LEFT PANEL: 3-D Robot View -----
%     ax1 = axes('Parent', fig, 'Units', 'normalized', ...
%         'Position', [0.01 0.02 0.60 0.94]);
%     hold(ax1, 'on');
% 
%     % (a) Render robot at the origin
%     show(robot, allQ(:,fi), 'Parent', ax1, ...
%         'PreservePlot', false, 'Visuals', 'on', 'Frames', 'off');
% 
%     % (b) Rigid-body transform of all rendered geometry to world position
%     ch = cos(heading(fi));  sh = sin(heading(fi));
%     R4 = [ ch -sh 0 pathX(fi); ...
%            sh  ch 0 pathY(fi); ...
%             0   0 1 0;         ...
%             0   0 0 1];
% 
%     pats = findobj(ax1, 'Type', 'Patch');
%     for pp = 1:numel(pats)
%         V  = get(pats(pp), 'Vertices');
%         Vw = (R4(1:3,1:3) * V' + R4(1:3,4))';
%         set(pats(pp), 'Vertices', Vw);
%     end
%     sfs = findobj(ax1, 'Type', 'Surface');
%     for ss = 1:numel(sfs)
%         Xd = get(sfs(ss), 'XData');
%         Yd = get(sfs(ss), 'YData');
%         Zd = get(sfs(ss), 'ZData');
%         sz0 = size(Xd);
%         c3  = [Xd(:)'; Yd(:)'; Zd(:)'];
%         c3w = R4(1:3,1:3) * c3 + R4(1:3,4);
%         set(sfs(ss), 'XData', reshape(c3w(1,:), sz0), ...
%                      'YData', reshape(c3w(2,:), sz0), ...
%                      'ZData', reshape(c3w(3,:), sz0));
%     end
% 
%     % (c) Colorize robot (hides toolbox frame artefacts)
%     colorizeSpider(ax1);
% 
%     % ---- Everything below is drawn AFTER colorize, so lines stay visible
% 
%     % (d) Planned path (dashed grey)
%     plot3(ax1, pathX, pathY, -0.002*ones(size(pathX)), ...
%         '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.8);
% 
%     % (e) Traversed path (solid blue)
%     plot3(ax1, pathX(1:fi), pathY(1:fi), -0.002*ones(1,fi), ...
%         '-', 'Color', [0.10 0.50 0.90], 'LineWidth', 3);
% 
%     % (f) Foot trails
%     for lg = 1:8
%         tr = squeeze(footTrails(1:fi, :, lg));
%         ok = ~any(isnan(tr), 2);
%         if sum(ok) > 1
%             plot3(ax1, tr(ok,1), tr(ok,2), tr(ok,3), ...
%                 '-', 'Color', [legColors(lg,:) 0.55], 'LineWidth', 1.4);
%         end
%         % Current foot marker
%         fp = footTrails(fi, :, lg);
%         if ~any(isnan(fp))
%             plot3(ax1, fp(1), fp(2), fp(3), 'o', ...
%                 'MarkerSize', 5, 'MarkerFaceColor', legColors(lg,:), ...
%                 'MarkerEdgeColor', 'k', 'LineWidth', 0.5);
%         end
%     end
% 
%     % (g) Direction arrow
%     aL = 0.045;
%     quiver3(ax1, pathX(fi), pathY(fi), 0.035, ...
%         aL*ch, aL*sh, 0, 0, ...
%         'Color', [0.85 0.15 0.15], 'LineWidth', 2.5, 'MaxHeadSize', 2);
% 
%     % (h) Ground grid
%     patch(ax1, [-0.12 0.95 0.95 -0.12], [-0.45 -0.45 0.45 0.45], ...
%         [-0.005 -0.005 -0.005 -0.005], ...
%         'FaceColor', [0.88 0.90 0.88], 'FaceAlpha', 0.25, 'EdgeColor', 'none');
%     for gg = -0.1:0.10:0.9
%         plot3(ax1, [gg gg], [-0.45 0.45], [-0.004 -0.004], ...
%             'Color', [0.65 0.67 0.63 0.25], 'LineWidth', 0.3);
%     end
%     for gg = -0.4:0.10:0.4
%         plot3(ax1, [-0.1 0.9], [gg gg], [-0.004 -0.004], ...
%             'Color', [0.65 0.67 0.63 0.25], 'LineWidth', 0.3);
%     end
% 
%     % (i) Axes styling  (camera follows robot)
%     ax1.Color = [0.95 0.96 0.98];
%     grid(ax1, 'on');  axis(ax1, 'equal');
%     cx = pathX(fi);  cy = pathY(fi);
%     xlim(ax1, [cx - 0.30,  cx + 0.30]);
%     ylim(ax1, [cy - 0.30,  cy + 0.30]);
%     zlim(ax1, [-0.22  0.22]);
%     view(ax1, 150, 28);
%     xlabel(ax1, 'X (m)'); ylabel(ax1, 'Y (m)'); zlabel(ax1, 'Z (m)');
%     ax1.GridColor = [0.70 0.72 0.75];
%     ax1.XColor = [0.30 0.30 0.35];
%     ax1.YColor = [0.30 0.30 0.35];
%     ax1.ZColor = [0.30 0.30 0.35];
%     camlight(ax1, 'headlight');
%     camlight(ax1, 'left');
%     lighting(ax1, 'gouraud');
%     title(ax1, sprintf('Path Navigation  --  Step %d / %d', fi, nPts), ...
%         'FontSize', 13, 'Color', [0.10 0.20 0.50]);
% 
%     %% ----- TOP-RIGHT PANEL: Top-Down Navigation Map -----
%     ax2 = axes('Parent', fig, 'Units', 'normalized', ...
%         'Position', [0.64 0.54 0.34 0.42]);
%     hold(ax2, 'on');
% 
%     % Planned path
%     plot(ax2, pathX, pathY, '--', 'Color', [0.50 0.50 0.50], 'LineWidth', 1.5);
%     % Traversed
%     plot(ax2, pathX(1:fi), pathY(1:fi), '-', ...
%         'Color', [0.10 0.50 0.90], 'LineWidth', 2.5);
%     % Robot position
%     plot(ax2, pathX(fi), pathY(fi), 'o', 'MarkerSize', 10, ...
%         'MarkerFaceColor', [0.85 0.15 0.15], 'MarkerEdgeColor', 'k');
%     % Direction
%     quiver(ax2, pathX(fi), pathY(fi), 0.035*ch, 0.035*sh, 0, ...
%         'Color', [0.85 0.15 0.15], 'LineWidth', 2, 'MaxHeadSize', 4);
%     % Start / End markers
%     plot(ax2, pathX(1),   pathY(1),   's', 'MarkerSize', 11, ...
%         'MarkerFaceColor', [0.15 0.80 0.15], 'MarkerEdgeColor', 'k');
%     plot(ax2, pathX(end), pathY(end), 'p', 'MarkerSize', 13, ...
%         'MarkerFaceColor', [0.95 0.85 0.10], 'MarkerEdgeColor', 'k');
%     text(ax2, pathX(1)  +0.015, pathY(1)  +0.022, 'START', ...
%         'FontSize', 8, 'FontWeight', 'bold', 'Color', [0.05 0.55 0.05]);
%     text(ax2, pathX(end)-0.065, pathY(end)+0.022, 'END', ...
%         'FontSize', 8, 'FontWeight', 'bold', 'Color', [0.70 0.05 0.05]);
%     % Progress text
%     pctDone = round(fi / nPts * 100);
%     text(ax2, 0.38, -0.14, sprintf('Progress: %d %%', pctDone), ...
%         'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.10 0.40 0.80]);
% 
%     grid(ax2, 'on'); axis(ax2, 'equal');
%     xlim(ax2, [-0.05 0.88]); ylim(ax2, [-0.18 0.18]);
%     xlabel(ax2, 'X (m)'); ylabel(ax2, 'Y (m)');
%     title(ax2, 'Top View  -  Navigation Path', ...
%         'FontSize', 11, 'Color', [0.10 0.20 0.50]);
%     ax2.Color = [0.97 0.97 0.98];
% 
%     %% ----- BOTTOM-RIGHT PANEL: Foot Tip Trajectory Detail -----
%     ax3 = axes('Parent', fig, 'Units', 'normalized', ...
%         'Position', [0.64 0.02 0.34 0.46]);
%     hold(ax3, 'on');
% 
%     hLeg = gobjects(8, 1);
%     for lg = 1:8
%         tr = squeeze(footTrails(1:fi, :, lg));
%         ok = ~any(isnan(tr), 2);
%         if sum(ok) > 1
%             plot3(ax3, tr(ok,1), tr(ok,2), tr(ok,3), '-', ...
%                 'Color', legColors(lg,:), 'LineWidth', 2);
%         end
%         % Dummy handle for legend
%         hLeg(lg) = plot3(ax3, nan, nan, nan, '-', ...
%             'Color', legColors(lg,:), 'LineWidth', 3);
%     end
% 
%     grid(ax3, 'on'); axis(ax3, 'equal');
%     view(ax3, 155, 30);
%     xlabel(ax3, 'X (m)'); ylabel(ax3, 'Y (m)'); zlabel(ax3, 'Z (m)');
%     title(ax3, 'End-Effector Foot Tip Trajectories', ...
%         'FontSize', 11, 'Color', [0.10 0.20 0.50]);
%     ax3.Color = [0.97 0.97 0.98];
%     legend(ax3, hLeg, legNames, 'Location', 'eastoutside', 'FontSize', 8);
% 
%     drawnow limitrate;
%     pause(0.02);
% end
% 
% fprintf('Animation complete.\n\n');
% 
% %% ==================== 8. FINAL BEAUTY SHOT ====================
% % Full summary figure showing the complete path and all foot trails
% fprintf('Generating summary figure ...\n');
% 
% figS = figure('Name', 'Octapod Simulation - Summary', ...
%     'NumberTitle', 'off', 'Color', [0.94 0.94 0.96], ...
%     'Position', [80 80 1300 650]);
% 
% % --- Left: 3-D overview ---
% axS1 = axes('Parent', figS, 'Units', 'normalized', ...
%     'Position', [0.02 0.05 0.55 0.88]);
% hold(axS1, 'on');
% 
% % Ground
% patch(axS1, [-0.12 0.95 0.95 -0.12], [-0.40 -0.40 0.40 0.40], ...
%     [-0.005 -0.005 -0.005 -0.005], ...
%     'FaceColor', [0.88 0.90 0.88], 'FaceAlpha', 0.20, 'EdgeColor', 'none');
% for gg = -0.1:0.10:0.9
%     plot3(axS1, [gg gg], [-0.4 0.4], [-0.004 -0.004], ...
%         'Color', [0.65 0.67 0.63 0.20], 'LineWidth', 0.3);
% end
% for gg = -0.4:0.10:0.4
%     plot3(axS1, [-0.1 0.9], [gg gg], [-0.004 -0.004], ...
%         'Color', [0.65 0.67 0.63 0.20], 'LineWidth', 0.3);
% end
% 
% % Path
% plot3(axS1, pathX, pathY, -0.002*ones(size(pathX)), ...
%     '-', 'Color', [0.10 0.50 0.90], 'LineWidth', 2.5);
% 
% % All foot trails
% hL = gobjects(8,1);
% for lg = 1:8
%     tr = squeeze(footTrails(:, :, lg));
%     ok = ~any(isnan(tr), 2);
%     if sum(ok) > 1
%         plot3(axS1, tr(ok,1), tr(ok,2), tr(ok,3), '-', ...
%             'Color', [legColors(lg,:) 0.7], 'LineWidth', 1.5);
%     end
%     hL(lg) = plot3(axS1, nan, nan, nan, '-', ...
%         'Color', legColors(lg,:), 'LineWidth', 3);
% end
% 
% % Show robot at final pose
% show(robot, allQ(:,end), 'Parent', axS1, ...
%     'PreservePlot', true, 'Visuals', 'on', 'Frames', 'off');
% % Transform to final world position
% chF = cos(heading(end));  shF = sin(heading(end));
% R4F = [ chF -shF 0 pathX(end); shF chF 0 pathY(end); 0 0 1 0; 0 0 0 1];
% patsF = findobj(axS1, 'Type', 'Patch');
% for pp = 1:numel(patsF)
%     tg = get(patsF(pp), 'Tag');
%     % Only transform robot patches (skip ground plane and trail patches)
%     if ~isempty(tg) || all(get(patsF(pp), 'FaceColor') == [0.88 0.90 0.88])
%         if ~isempty(tg)
%             V = get(patsF(pp), 'Vertices');
%             Vw = (R4F(1:3,1:3) * V' + R4F(1:3,4))';
%             set(patsF(pp), 'Vertices', Vw);
%         end
%     end
% end
% sfsF = findobj(axS1, 'Type', 'Surface');
% for ss = 1:numel(sfsF)
%     Xd = get(sfsF(ss), 'XData');
%     Yd = get(sfsF(ss), 'YData');
%     Zd = get(sfsF(ss), 'ZData');
%     sz0 = size(Xd);
%     c3 = [Xd(:)'; Yd(:)'; Zd(:)'];
%     c3w = R4F(1:3,1:3) * c3 + R4F(1:3,4);
%     set(sfsF(ss), 'XData', reshape(c3w(1,:), sz0), ...
%                   'YData', reshape(c3w(2,:), sz0), ...
%                   'ZData', reshape(c3w(3,:), sz0));
% end
% 
% % Start / end
% plot3(axS1, pathX(1), pathY(1), 0.01, 's', 'MarkerSize', 14, ...
%     'MarkerFaceColor', [0.15 0.80 0.15], 'MarkerEdgeColor', 'k');
% plot3(axS1, pathX(end), pathY(end), 0.01, 'p', 'MarkerSize', 16, ...
%     'MarkerFaceColor', [0.95 0.85 0.10], 'MarkerEdgeColor', 'k');
% text(axS1, pathX(1)+0.01, pathY(1)+0.03, 0.01, 'START', ...
%     'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.05 0.55 0.05]);
% text(axS1, pathX(end)-0.06, pathY(end)+0.03, 0.01, 'END', ...
%     'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.70 0.05 0.05]);
% 
% axS1.Color = [0.95 0.96 0.98];
% grid(axS1, 'on'); axis(axS1, 'equal');
% view(axS1, 160, 35);
% xlim(axS1, [-0.10 0.92]); ylim(axS1, [-0.35 0.35]); zlim(axS1, [-0.20 0.20]);
% xlabel(axS1, 'X (m)'); ylabel(axS1, 'Y (m)'); zlabel(axS1, 'Z (m)');
% axS1.GridColor = [0.70 0.72 0.75];
% camlight(axS1, 'headlight'); camlight(axS1, 'left');
% lighting(axS1, 'gouraud');
% legend(axS1, hL, legNames, 'Location', 'northeast', 'FontSize', 8);
% title(axS1, 'Complete Path Navigation  -  All End-Effector Trails', ...
%     'FontSize', 13, 'Color', [0.10 0.20 0.50]);
% 
% % --- Right: Top-down full summary ---
% axS2 = axes('Parent', figS, 'Units', 'normalized', ...
%     'Position', [0.60 0.08 0.38 0.84]);
% hold(axS2, 'on');
% 
% % Path
% plot(axS2, pathX, pathY, '-', 'Color', [0.10 0.50 0.90], 'LineWidth', 2.5);
% 
% % Foot trails (top-down projection)
% for lg = 1:8
%     tr = squeeze(footTrails(:, :, lg));
%     ok = ~any(isnan(tr), 2);
%     if sum(ok) > 1
%         plot(axS2, tr(ok,1), tr(ok,2), '-', ...
%             'Color', [legColors(lg,:) 0.5], 'LineWidth', 1.2);
%     end
% end
% 
% % Robot snapshots along path (every 40 steps, show position marker)
% for snap = 1:40:nPts
%     ch2 = cos(heading(snap)); sh2 = sin(heading(snap));
%     % Draw a small rectangle representing chassis
%     hw = 0.012;  hl = 0.018;
%     corners = [ hl -hw; hl hw; -hl hw; -hl -hw; hl -hw];
%     rotC = corners * [ch2 sh2; -sh2 ch2];
%     plot(axS2, rotC(:,1)+pathX(snap), rotC(:,2)+pathY(snap), ...
%         '-', 'Color', [0.30 0.30 0.30], 'LineWidth', 1.5);
%     fill(axS2, rotC(:,1)+pathX(snap), rotC(:,2)+pathY(snap), ...
%         [0.50 0.55 0.60], 'FaceAlpha', 0.4, 'EdgeColor', [0.30 0.30 0.30]);
% end
% 
% % Start / End
% plot(axS2, pathX(1), pathY(1), 's', 'MarkerSize', 12, ...
%     'MarkerFaceColor', [0.15 0.80 0.15], 'MarkerEdgeColor', 'k');
% plot(axS2, pathX(end), pathY(end), 'p', 'MarkerSize', 14, ...
%     'MarkerFaceColor', [0.95 0.85 0.10], 'MarkerEdgeColor', 'k');
% text(axS2, pathX(1)+0.015, pathY(1)+0.022, 'START', ...
%     'FontSize', 9, 'FontWeight', 'bold', 'Color', [0.05 0.55 0.05]);
% text(axS2, pathX(end)-0.06, pathY(end)+0.022, 'END', ...
%     'FontSize', 9, 'FontWeight', 'bold', 'Color', [0.70 0.05 0.05]);
% 
% grid(axS2, 'on'); axis(axS2, 'equal');
% xlim(axS2, [-0.05 0.88]); ylim(axS2, [-0.20 0.20]);
% xlabel(axS2, 'X (m)'); ylabel(axS2, 'Y (m)');
% title(axS2, 'Top View  -  Path & Foot Tip Traces', ...
%     'FontSize', 12, 'Color', [0.10 0.20 0.50]);
% axS2.Color = [0.97 0.97 0.98];
% 
% fprintf('Done!  Summary figure is ready.\n');
