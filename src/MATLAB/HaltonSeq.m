% Main Script: Halton Sequence 3D Generation and Analysis
clc; clear; close all;

num_points = 1500; % Number of points to generate for each 3D space

% Define 10 different sets of 3 prime bases.
% Sets 1-5 use relatively small primes.
% Sets 6-10 use progressively larger primes to demonstrate correlation.
prime_sets = [
    2,  3,  5;    % Set 1 (Small)
    5,  7, 11;    % Set 2
    13, 17, 19;   % Set 3
    23, 29, 31;   % Set 4
    41, 43, 47;   % Set 5 (Medium)
    71, 73, 79;   % Set 6 (Large)
    101, 103, 107; % Set 7
    191, 193, 197; % Set 8
    401, 409, 419; % Set 9 (Very Large)
    821, 823, 827  % Set 10 (Extremely Large)
];

figure('Position', [100, 100, 1200, 800], 'Name', 'Halton Sequences in 3D');

for p = 1:10
    bases = prime_sets(p, :);
    points = zeros(num_points, 3);
    
    % Generate points for the 3 dimensions
    for dim = 1:3
        for i = 1:num_points
            points(i, dim) = custom_halton(i, bases(dim));
        end
    end
    
    % Plotting the 3D Scatter
    subplot(2, 5, p);
    scatter3(points(:,1), points(:,2), points(:,3), 5, 'filled', 'MarkerFaceAlpha', 0.6);
    title(sprintf('Bases: %d, %d, %d', bases(1), bases(2), bases(3)));
    xlabel('X'); ylabel('Y'); zlabel('Z');
    grid on;
    view(45, 30); % Set uniform viewing angle to see correlations easily
end

sgtitle('3D Space Generation using Halton Sequences with Varying Prime Bases');

% --- Custom Function to calculate Halton value ---
function h = custom_halton(index, base)
    h = 0;
    f = 1 / base;
    i = index;
    while i > 0
        remainder = mod(i, base);
        h = h + f * remainder;
        i = floor(i / base);
        f = f / base;
    end
end