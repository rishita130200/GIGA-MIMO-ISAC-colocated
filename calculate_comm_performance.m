function [sinr_users, rate_users] = calculate_comm_performance(H_channel, W_hybrid, params)
    K = params.K;
    N_ue = params.N_ue;
    
    sinr_users = zeros(K, 1);
    rate_users = zeros(K, 1);
    
    % Proper noise calculation
    noise_var = params.noise_power / params.Nsc;
    
    % Get effective number of streams
    num_streams = min(size(W_hybrid, 2), K);
    
    for k = 1:K
        % Get user's effective channel
        H_k = H_channel((k-1)*N_ue + (1:N_ue), :);
        h_k = mean(H_k, 1);  % Combine UE antennas
        
        if k <= num_streams
            % Signal power for user k
            signal = abs(h_k * W_hybrid(:, k))^2;
            
            % Interference from all other streams
            interference = 0;
            for j = 1:num_streams
                if j ~= k
                    interference = interference + abs(h_k * W_hybrid(:, j))^2;
                end
            end
            
            % SINR with proper scaling
            sinr_users(k) = signal / (interference + noise_var);
        else
            % No dedicated stream for this user
            sinr_users(k) = 0.01;  % Minimum SINR
        end
        
        rate_users(k) = log2(1 + sinr_users(k));
    end
end