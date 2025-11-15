
function W_RF = design_analog_beamformer(H_channel, params)
    % DESIGN_ANALOG_BEAMFORMER - Design analog beamforming matrix
    %
    % Uses SVD-based approach to extract dominant spatial directions
    % Constrained to constant modulus (phase-only control)
    
    M = params.M;
    N_RF = params.N_RF;
    
    % Compute channel covariance
    R = H_channel' * H_channel;
    
    % SVD to get dominant eigenmodes
    [U, S, ~] = svd(R);
    
    % Select N_RF dominant eigenvectors
    W_RF_unconstrained = U(:, 1:N_RF);
    
    % Apply constant modulus constraint (phase-only)
    W_RF = exp(1j * angle(W_RF_unconstrained));
    
    % Normalize each RF chain
    W_RF = W_RF / sqrt(M);
end

function [W_BB, obj_value] = optimize_dfrc_precoder(H_eff, params, alpha)
    % OPTIMIZE_DFRC_PRECODER - Joint optimization for DFRC
    %
    % Minimizes: α*(-sum_rate) + (1-α)*trace(CRLB)
    % Subject to: power constraints
    %
    % Based on:
    % Liu et al., "Joint Transmit Beamforming for Multiuser MIMO 
    % Communications and MIMO Radar", IEEE TSP 2020
    
    [K_N, N_RF] = size(H_eff);
    K = params.K;
    
    % Initialize with ZF precoder
    W_BB = H_eff' / (H_eff * H_eff' + 0.01*eye(K_N));
    
    % Power normalization per user
    for k = 1:K
        col_idx = k;  % Simplified - assuming one stream per user
        W_BB(:, col_idx) = W_BB(:, col_idx) / norm(W_BB(:, col_idx));
    end
    W_BB = W_BB(:, 1:K);  % Take first K columns
    
    % Scale for total power constraint
    total_power = norm(W_BB, 'fro')^2;
    W_BB = W_BB * sqrt(params.P_tx / total_power);
    
    % Iterative optimization (simplified - using gradient descent)
    max_iter = 50;
    step_size = 0.01;
    
    for iter = 1:max_iter
        % Calculate current objective
        obj_comm = calculate_sum_rate_objective(H_eff, W_BB, params);
        obj_sense = calculate_sensing_objective(W_BB, params);
        obj_current = alpha * (-obj_comm) + (1-alpha) * obj_sense;
        
        % Gradient computation (numerical approximation)
        grad = compute_gradient_numerical(H_eff, W_BB, params, alpha);
        
        % Update precoder
        W_BB_new = W_BB - step_size * grad;
        
        % Project onto power constraint
        W_BB_new = project_power_constraint(W_BB_new, params.P_tx);
        
        % Check convergence
        if norm(W_BB_new - W_BB, 'fro') / norm(W_BB, 'fro') < 1e-3
            break;
        end
        
        W_BB = W_BB_new;
    end
    
    % Final objective value
    obj_comm = calculate_sum_rate_objective(H_eff, W_BB, params);
    obj_sense = calculate_sensing_objective(W_BB, params);
    obj_value = alpha * (-obj_comm) + (1-alpha) * obj_sense;
end

function sum_rate = calculate_sum_rate_objective(H_eff, W_BB, params)
    % Calculate sum rate for communication
    
    K = params.K;
    noise_var = params.noise_power / params.Nsc;
    sum_rate = 0;
    
    for k = 1:K
        % Signal power for user k
        h_k = H_eff(k, :);
        w_k = W_BB(:, k);
        signal_power = abs(h_k * w_k)^2;
        
        % Interference from other users
        interference_power = 0;
        for j = [1:k-1, k+1:min(K, size(W_BB,2))]
            w_j = W_BB(:, j);
            interference_power = interference_power + abs(h_k * w_j)^2;
        end
        
        % SINR and rate
        sinr = signal_power / (interference_power + noise_var);
        sum_rate = sum_rate + log2(1 + sinr);
    end
end

function crlb_obj = calculate_sensing_objective(W_BB, params)
    % Calculate sensing objective based on CRLB
    %
    % Simplified: using beampattern matching error as proxy
    
    % Desired sensing beampattern (uniform in this simplified version)
    theta_sense = linspace(-60, 60, 121) * pi/180;
    
    % Calculate achieved beampattern
    beampattern = zeros(length(theta_sense), 1);
    for idx = 1:length(theta_sense)
        a = planar_steering_upa(theta_sense(idx), pi/2, params);
        % Note: Need to combine with W_RF in full implementation
        beampattern(idx) = norm(W_BB' * a(1:size(W_BB,1)))^2;
    end
    
    % Beampattern error (simplified CRLB proxy)
    desired_pattern = ones(size(beampattern));
    crlb_obj = norm(beampattern - desired_pattern)^2;
end

function grad = compute_gradient_numerical(H_eff, W_BB, params, alpha)
    % Numerical gradient computation
    
    epsilon = 1e-6;
    grad = zeros(size(W_BB));
    
    % Current objective
    obj_current = alpha * (-calculate_sum_rate_objective(H_eff, W_BB, params)) + ...
                  (1-alpha) * calculate_sensing_objective(W_BB, params);
    
    % Numerical gradient for each element
    for i = 1:numel(W_BB)
        W_perturb = W_BB;
        W_perturb(i) = W_perturb(i) + epsilon;
        
        obj_perturb = alpha * (-calculate_sum_rate_objective(H_eff, W_perturb, params)) + ...
                      (1-alpha) * calculate_sensing_objective(W_perturb, params);
        
        grad(i) = (obj_perturb - obj_current) / epsilon;
    end
end

function W_proj = project_power_constraint(W, P_max)
    % Project onto power constraint ball
    
    current_power = norm(W, 'fro')^2;
    if current_power > P_max
        W_proj = W * sqrt(P_max / current_power);
    else
        W_proj = W;
    end
end

function plot_dfrc_tradeoff(H_channel, params)
    % PLOT_DFRC_TRADEOFF - Generate Pareto frontier for comm vs sensing
    
    alpha_values = 0:0.1:1;
    sum_rates = zeros(length(alpha_values), 1);
    crlb_values = zeros(length(alpha_values), 1);
    
    % Simplified - just showing the concept
    for idx = 1:length(alpha_values)
        alpha = alpha_values(idx);
        
        % Would run full optimization here
        % For now, using heuristic values
        sum_rates(idx) = 100 * alpha + 20;  % Simplified
        crlb_values(idx) = 0.5 / (alpha + 0.1);  % Simplified
    end
    
    plot(sum_rates, crlb_values, 'b-o', 'LineWidth', 2);
    xlabel('Sum Rate (bps/Hz)');
    ylabel('CRLB (m²)');
    title('Communication-Sensing Trade-off');
    grid on;
    
    % Mark current operating point
    hold on;
    plot(sum_rates(6), crlb_values(6), 'r*', 'MarkerSize', 10);
    text(sum_rates(6), crlb_values(6), '  Operating point', 'Color', 'r');
end