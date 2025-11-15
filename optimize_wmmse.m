function [W_optimal, obj_value] = optimize_wmmse(H_channel, params, alpha)
    % OPTIMIZE_WMMSE - Weighted MMSE algorithm for DFRC
    
    [K_total, M_or_NRF] = size(H_channel);
    K = min(params.K, K_total);
    noise_var = params.noise_power / params.Nsc;
    
    % Detect if hybrid or fully digital
    is_hybrid = (M_or_NRF == params.N_RF);
    if is_hybrid
        fprintf('WMMSE for hybrid: N_RF=%d\n', M_or_NRF);
        M_eff = M_or_NRF;  % Actually N_RF
    else
        fprintf('WMMSE for fully digital: M=%d\n', M_or_NRF);
        M_eff = M_or_NRF;  % Full M
    end
    
    % Initialize
    W = H_channel(1:K, :)' / norm(H_channel(1:K, :), 'fro');
    W = W(:, 1:K) * sqrt(params.P_tx);
    
    % WMMSE iterations
    max_iter = 50;
    obj_prev = -inf;
    
    fprintf('Running WMMSE optimization...\n');
    
    for iter = 1:max_iter
        % Step 1: Update MMSE receivers U
        U = zeros(K, K);
        for k = 1:K
            h_k = H_channel(k, :);
            
            % Received signal covariance
            R_k = noise_var * eye(1);
            for j = 1:K
                R_k = R_k + (h_k * W(:, j)) * (h_k * W(:, j))';
            end
            
            % MMSE receiver
            u_k = (h_k * W(:, k))' / R_k;
            U(k, k) = u_k;
        end
        
        % Step 2: Update MSE weights E
        E = zeros(K, K);
        for k = 1:K
            h_k = H_channel(k, :);
            e_k = abs(U(k, k))^2 * (noise_var + sum(abs(h_k * W).^2)) - ...
                  2*real(U(k, k) * h_k * W(:, k)) + 1;
            E(k, k) = 1 / max(e_k, 1e-10);  % Avoid division by zero
        end
        
        % Step 3: Update transmit beamformer W
        A = zeros(M_eff, M_eff);
        b = zeros(M_eff, K);
        
        for k = 1:K
            h_k = H_channel(k, :);
            w_k = alpha * E(k, k);
            
            A = A + w_k * abs(U(k, k))^2 * (h_k' * h_k);
            b(:, k) = w_k * U(k, k)' * h_k';
        end
        
        % Add sensing objective (adapted for hybrid)
        if alpha < 1
            theta_sense = linspace(-60, 60, 21) * pi/180;  % Reduced for speed
            A_sense = zeros(M_eff, M_eff);
            
            if is_hybrid
                % For hybrid: create effective sensing vectors
                for idx = 1:length(theta_sense)
                    % Create random phase vector for sensing
                    a_eff = exp(1j*2*pi*rand(M_eff, 1)) / sqrt(M_eff);
                    A_sense = A_sense + (1-alpha) * (a_eff * a_eff');
                end
            else
                % For fully digital: use actual steering vectors
                for idx = 1:length(theta_sense)
                    a_theta = planar_steering_upa(theta_sense(idx), pi/2, params);
                    A_sense = A_sense + (1-alpha) * (a_theta * a_theta');
                end
            end
            
            A = A + A_sense / length(theta_sense);
        end
        
        % Regularization
        A = A + 1e-4 * eye(M_eff);
        
        % Solve for W
        W_new = A \ b;
        
        % Power constraint
        W_new = W_new * sqrt(params.P_tx / norm(W_new, 'fro')^2);
        
        % Calculate objective
        sum_rate = 0;
        for k = 1:K
            h_k = H_channel(k, :);
            sig = abs(h_k * W_new(:, k))^2;
            intf = sum(abs(h_k * W_new(:, [1:k-1, k+1:K])).^2);
            SINR_k = sig / (intf + noise_var);
            sum_rate = sum_rate + log2(1 + SINR_k);
        end
        
        obj_current = alpha * sum_rate;
        
        % Check convergence
        if iter > 1 && abs(obj_current - obj_prev) / abs(obj_prev) < 1e-3
            fprintf('WMMSE converged at iteration %d\n', iter);
            break;
        end
        
        obj_prev = obj_current;
        W = W_new;
    end
    
    W_optimal = W;
    obj_value = obj_current;
    
    fprintf('WMMSE complete. Sum rate: %.2f bps/Hz\n', sum_rate);
end