function [W_RF, W_BB] = hybrid_precoding_constrained(H_channel, params)
    % HYBRID_PRECODING_CONSTRAINED - Phase-only RF, unconstrained BB
    
    M = params.M;
    N_RF = params.N_RF;
    K = params.K;
    
    fprintf('Designing phase-only RF precoder...\n');
    
    % Step 1: Get optimal unconstrained precoder
    [U, S, V] = svd(H_channel);
    W_opt = V(:, 1:min(K, size(V,2)));  % M×K optimal precoder
    
    % Step 2: Initialize phase-only RF precoder
    % Use first N_RF columns of V for RF initialization
    V_RF = V(:, 1:min(N_RF, size(V,2)));
    W_RF = exp(1j * angle(V_RF));
    W_RF = W_RF / sqrt(M);
    
    % Step 3: Simple alternating optimization
    max_iter = 5;  % Reduced for speed
    
    for iter = 1:max_iter
        % Fix W_RF, solve for W_BB
        H_eff = H_channel(1:K, :) * W_RF;  % K×N_RF effective channel
        
        % Baseband precoder: N_RF×K
        W_BB = pinv(H_eff) * H_channel(1:K, :) * W_opt;
        
        % Fix W_BB, update W_RF (simplified - just phase extraction)
        if iter < max_iter
            % Target for RF: approximate W_opt with W_RF * W_BB
            W_target = W_opt * pinv(W_BB);  % M×N_RF
            
            % Extract phases only
            for m = 1:M
                for n = 1:min(N_RF, size(W_target, 2))
                    W_RF(m, n) = exp(1j * angle(W_target(m, n))) / sqrt(M);
                end
            end
        end
    end
    
    % Ensure W_BB has correct dimensions
    if size(W_BB, 2) < K
        % Pad with zeros if needed
        W_BB = [W_BB, zeros(N_RF, K - size(W_BB, 2))];
    elseif size(W_BB, 2) > K
        % Truncate if needed
        W_BB = W_BB(:, 1:K);
    end
    
    % Power normalization
    W_hybrid = W_RF * W_BB;
    scale = sqrt(params.P_tx / norm(W_hybrid, 'fro')^2);
    W_BB = W_BB * scale;
    
    fprintf('Hybrid precoding complete (RF: %d chains, Users: %d)\n', N_RF, K);
    fprintf('RF precoder: %d×%d (phase-only)\n', M, N_RF);
    fprintf('BB precoder: %d×%d (unconstrained)\n', N_RF, K);
end