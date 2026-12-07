%% =========================================================
%  CONVEX POLYHEDRA COLLISION DETECTION — Separating Axis Theorem (SAT)
%  =========================================================
%  Algorithm: For two convex polyhedra P and Q, they do NOT collide if
%  and only if there exists a separating hyperplane whose normal is one of:
%    1. A face normal of P
%    2. A face normal of Q
%    3. The cross product of an edge from P and an edge from Q
%
%  Reference: "Real-Time Collision Detection" — Ericson (2005)
%% =========================================================

%% -------------------------------------------------------
%  EXAMPLE 1: Two non-colliding cubes (separated along X)
%% -------------------------------------------------------
fprintf('===== Example 1: Two Separated Cubes =====\n');
[V1, F1] = makeCube([0 0 0], 1);          % Cube 1 centred at origin
[V2, F2] = makeCube([3 0 0], 1);          % Cube 2 far along X
[col, ax] = checkCollision(V1, F1, V2, F2);
printResult(col, ax);
visualize(V1, F1, V2, F2, col, 'Example 1 – Separated Cubes');

%% -------------------------------------------------------
%  EXAMPLE 2: Two colliding / overlapping cubes
%% -------------------------------------------------------
fprintf('\n===== Example 2: Two Overlapping Cubes =====\n');
[V3, F3] = makeCube([0 0 0], 2);          % Cube of side 2
[V4, F4] = makeCube([1 0 0], 2);          % Shifted by 1 → overlap
[col2, ax2] = checkCollision(V3, F3, V4, F4);
printResult(col2, ax2);
visualize(V3, F3, V4, F4, col2, 'Example 2 – Overlapping Cubes');

%% -------------------------------------------------------
%  EXAMPLE 3: Cube vs Tetrahedron (no collision)
%% -------------------------------------------------------
fprintf('\n===== Example 3: Cube vs Distant Tetrahedron =====\n');
[V5, F5] = makeCube([0 0 0], 1);
[V6, F6] = makeTetrahedron([5 5 5], 1);
[col3, ax3] = checkCollision(V5, F5, V6, F6);
printResult(col3, ax3);
visualize(V5, F5, V6, F6, col3, 'Example 3 – Cube vs Distant Tetrahedron');

%% -------------------------------------------------------
%  EXAMPLE 4: Cube vs Touching Tetrahedron (boundary case)
%% -------------------------------------------------------
fprintf('\n===== Example 4: Cube vs Touching Tetrahedron =====\n');
[V7, F7] = makeCube([0 0 0], 2);          % Cube spans [-1,1]^3
[V8, F8] = makeTetrahedron([2 0 0], 1);   % Tetrahedron just touching face
[col4, ax4] = checkCollision(V7, F7, V8, F8);
printResult(col4, ax4);
visualize(V7, F7, V8, F8, col4, 'Example 4 – Cube vs Touching Tetrahedron');

%% =========================================================
%  CORE FUNCTION: checkCollision
%% =========================================================
function [colliding, sep_axis] = checkCollision(V1, F1, V2, F2)
% checkCollision — Separating Axis Theorem for two convex polyhedra
%
%   INPUTS
%     V1, V2  : Nx3 / Mx3 matrices of vertex coordinates
%     F1, F2  : Cell arrays of face index vectors  {[i j k], ...}
%
%   OUTPUTS
%     colliding  : logical  — true if the polyhedra intersect
%     sep_axis   : 1×3 unit vector of the separating axis ([] if colliding)

    colliding = true;
    sep_axis  = [];

    % --- Step 1: Compute face normals and unique edges ---
    [N1, E1] = polyhedronData(V1, F1);
    [N2, E2] = polyhedronData(V2, F2);

    % --- Step 2: Build candidate separating axes ---
    axes = [N1; N2];                    % Face normals from both polyhedra

    % Edge × Edge cross products
    for i = 1:size(E1,1)
        for j = 1:size(E2,1)
            ax = cross(E1(i,:), E2(j,:));
            len = norm(ax);
            if len > 1e-10             % Skip near-parallel edges
                axes(end+1,:) = ax / len;
            end
        end
    end

    % --- Step 3: Test each axis for separation ---
    for k = 1:size(axes,1)
        ax = axes(k,:);

        % Project all vertices of each polyhedron onto axis
        proj1 = V1 * ax';
        proj2 = V2 * ax';

        % Separation check: intervals do not overlap
        if min(proj2) > max(proj1) + 1e-9 || min(proj1) > max(proj2) + 1e-9
            colliding = false;
            sep_axis  = ax;
            return;
        end
    end
    % No separating axis found → polyhedra collide
end

%% =========================================================
%  HELPER: polyhedronData
%% =========================================================
function [normals, edges] = polyhedronData(V, F)
% polyhedronData — Extract outward face normals and unique edge directions
%
%   INPUTS
%     V : Nx3 vertex matrix
%     F : cell array of face index lists
%
%   OUTPUTS
%     normals : Fx3 matrix of unit face normals
%     edges   : Ex3 matrix of unique unit edge direction vectors

    normals = zeros(numel(F), 3);
    edgeSet = [];

    for i = 1:numel(F)
        idx = F{i};
        if numel(idx) < 3, continue; end

        % Use first three vertices to compute face normal
        a = V(idx(2),:) - V(idx(1),:);
        b = V(idx(3),:) - V(idx(1),:);
        n = cross(a, b);
        len = norm(n);
        if len > 1e-10
            normals(i,:) = n / len;
        end

        % Collect edges as vertex-pair directions
        for j = 1:numel(idx)
            v1 = V(idx(j),:);
            v2 = V(idx(mod(j, numel(idx)) + 1),:);
            e  = v2 - v1;
            en = norm(e);
            if en > 1e-10
                edgeSet(end+1,:) = e / en;
            end
        end
    end

    % De-duplicate edge directions (up to sign)
    edges = uniqueAxes(edgeSet);
end

%% =========================================================
%  HELPER: uniqueAxes
%  Remove duplicate axes (considering a and -a as identical)
%% =========================================================
function out = uniqueAxes(axes)
    if isempty(axes)
        out = zeros(0,3);
        return;
    end
    out = axes(1,:);
    for i = 2:size(axes,1)
        a = axes(i,:);
        isDup = false;
        for j = 1:size(out,1)
            if norm(cross(a, out(j,:))) < 1e-8
                isDup = true; break;
            end
        end
        if ~isDup
            out(end+1,:) = a;
        end
    end
end

%% =========================================================
%  HELPER: makeCube
%  Create a unit cube centred at 'centre' with given side length
%% =========================================================
function [V, F] = makeCube(centre, side)
    h = side / 2;
    V = [centre(1)-h  centre(2)-h  centre(3)-h;   % 1
         centre(1)+h  centre(2)-h  centre(3)-h;   % 2
         centre(1)+h  centre(2)+h  centre(3)-h;   % 3
         centre(1)-h  centre(2)+h  centre(3)-h;   % 4
         centre(1)-h  centre(2)-h  centre(3)+h;   % 5
         centre(1)+h  centre(2)-h  centre(3)+h;   % 6
         centre(1)+h  centre(2)+h  centre(3)+h;   % 7
         centre(1)-h  centre(2)+h  centre(3)+h];  % 8

    F = {[1 4 3 2],  ...  % bottom  (-Z face)
         [5 6 7 8],  ...  % top     (+Z face)
         [1 2 6 5],  ...  % front   (-Y face)
         [3 4 8 7],  ...  % back    (+Y face)
         [1 5 8 4],  ...  % left    (-X face)
         [2 3 7 6]};      % right   (+X face)
end

%% =========================================================
%  HELPER: makeTetrahedron
%  Create a regular tetrahedron centred at 'centre' with given size
%% =========================================================
function [V, F] = makeTetrahedron(centre, size)
    s = size;
    V = [centre(1)     centre(2)     centre(3)+s;
         centre(1)     centre(2)+s   centre(3)-s/2;
         centre(1)-s   centre(2)-s/2 centre(3)-s/2;
         centre(1)+s   centre(2)-s/2 centre(3)-s/2];
    F = {[1 3 2], [1 2 4], [1 4 3], [2 3 4]};
end

%% =========================================================
%  HELPER: printResult
%% =========================================================
function printResult(col, ax)
    if col
        fprintf('Result: COLLISION DETECTED\n');
    else
        fprintf('Result: NO COLLISION — Separating axis: [%.3f, %.3f, %.3f]\n', ...
                ax(1), ax(2), ax(3));
    end
end

%% =========================================================
%  HELPER: visualize
%% =========================================================
function visualize(V1, F1, V2, F2, col, titleStr)
    figure('Name', titleStr, 'NumberTitle', 'off');
    hold on; axis equal; grid on; view(3);
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title(titleStr, 'FontWeight', 'bold');

    if col
        c1 = [0.85 0.2 0.2];   % Red — colliding
        c2 = [0.85 0.5 0.2];
    else
        c1 = [0.2 0.5 0.85];   % Blue — separate
        c2 = [0.2 0.75 0.4];
    end

    drawPoly(V1, F1, c1);
    drawPoly(V2, F2, c2);

    legend({'Polyhedron P', 'Polyhedron Q'}, 'Location', 'best');
end

function drawPoly(V, F, col)
    for i = 1:numel(F)
        idx  = [F{i}, F{i}(1)];
        pts  = V(idx, :);
        fill3(pts(:,1), pts(:,2), pts(:,3), col, ...
              'FaceAlpha', 0.4, 'EdgeColor', col*0.6, 'LineWidth', 1.2);
    end
end