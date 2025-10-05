% MATLAB Code for Analyzing Static Synthetic Output for Non-Minimum Phase HSV

% Define system parameters
m = 147.9; % Mass of the vehicle (slug)
g = 32.17; % Gravitational acceleration (ft/s^2)
S = 17; % Reference area (ft^2)
h0 = 85000; % Nominal altitude (ft)

% Define ranges for lambda_b
lambda_b_range = -1000:1:1000;
num_points = length(lambda_b_range);
stable_roots = zeros(num_points, 1);
unstable = [];


% Analyze stability over the range of lambda_b
for i = 1:num_points
    lambda_b = lambda_b_range(i);
    roots = compute_zero_dynamics(lambda_b);
    
    % Check if any root is in the right half plane
    if all(real(roots) < 0)
        stable_roots(i) = 1; % Mark as stable
    else
        unstable = [unstable; lambda_b]; % Collect unstable values
    end
end

% Plot the root locus
figure;
plot(lambda_b_range, stable_roots, 'b-', 'LineWidth', 2);
title('Root Locus of Linearized Zero Dynamics');
xlabel('lambda_b');
ylabel('Stability (1 = stable, 0 = unstable)');
grid on;

% Display results
if isempty(unstable)
    disp('All lambda_b values yield stable zero dynamics.');
else
    disp('Unstable lambda_b values:');
    disp(unstable);
end

% Function to compute the zero dynamics for given lambda_b
function [roots] = compute_zero_dynamics(lambda_b)
    % Define the system dynamics matrix based on lambda_b
    m = 147.9; % Mass of the vehicle (slug)
    g = 32.17; % Gravitational acceleration (ft/s^2)
    A = [0 1; 
         -g/m lambda_b/m]; % Example A matrix for system dynamics
    % Compute the eigenvalues (roots of the characteristic equation)
    roots = eig(A);
end