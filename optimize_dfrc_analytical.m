function [W_BB, obj_value] = optimize_dfrc_analytical(H_eff, params, alpha)
    % IMPROVED OPTIMIZATION - Better initialization and convergence
    
    [K_N, N_RF] = size(H_eff);
    K = params.K;
    
    % FIX 1: Use Zero-Forcing initialization (much better than MRT)
    reg_factor = 0.01;  % Regularization
    W_BB = H_eff' / (H_eff * H_eff' + reg_factor * eye(K_N));
    
    % FIX 2: Select only K columns for K users
    W_BB = W_BB(:, 1:min(K, size(W_BB,2)));
    
    % FIX 3: Proper power normalization
    W_BB = W_BB * sqrt(params.P_tx / norm(W_BB, 'fro')^2);
    
    % Optimization parameters
    max_iter = 30;  % More iterations
    step_size = 0.05;  % Smaller step size
    momentum = 0.9;
    grad_prev = 0;
    
    best_W = W_BB;
    best_obj = -inf;
    
    for iter = 1:max_iter
        % Calculate SINR properly
        H_W = H_eff(1:K, :) * W_BB;  % Use only K users
        
        % Diagonal signal power
        signal_power = abs(diag(H_W)).^2;
        
        % Total received power per user
        total_power = sum(abs(H_W).^2, 2);
        
        % Interference = total - signal
        interference_power = total_power - signal_power;
        
        % SINR calculation
        noise_var = params.noise_power / params.Nsc;
        SINR = signal_power ./ (interference_power + noise_var);
        
        % Sum-rate gradient
        gamma_factor = SINR ./ (1 + SINR);
        grad_rate = H_eff(1:K, :)' * (diag(gamma_factor) * H_W);
        
        % Sensing gradient (beampattern uniformity)
        grad_sensing = 4 * W_BB * (W_BB' * W_BB - eye(size(W_BB, 2)));
        
        % Combined gradient
        grad = alpha * grad_rate / norm(grad_rate, 'fro') - ...
               (1-alpha) * grad_sensing / norm(grad_sensing, 'fro');
        
        % Momentum
        grad = momentum * grad_prev + (1-momentum) * grad;
        grad_prev = grad;
        
        % Update
        W_new = W_BB + step_size * grad;  % Note: + instead of -
        
        % Power constraint
        W_new = W_new * sqrt(params.P_tx / norm(W_new, 'fro')^2);
        
        % Calculate objective
        obj_current = alpha * sum(log2(1 + SINR));
        
        % Keep best solution
        if obj_current > best_obj
            best_obj = obj_current;
            best_W = W_new;
        end
        
        % Convergence check
        if norm(W_new - W_BB, 'fro') / norm(W_BB, 'fro') < 1e-4
            break;
        end
        
        W_BB = W_new;
    end
    
    W_BB = best_W;
    obj_value = best_obj;
end