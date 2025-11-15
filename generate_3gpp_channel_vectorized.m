function [H_channel, channel_info] = generate_3gpp_channel_vectorized(params, antenna_positions, user_positions)
    % CORRECTED: Match original function signature
    % Inputs: params, antenna_positions (M×3), user_positions (K×3)
    
    M = params.M;
    K = params.K;
    N_ue = params.N_ue;
    
    % Extract BS position from antenna positions (center of array)
    BS_pos = mean(antenna_positions, 1);  % Average position = BS center
    
    % Vectorized distance calculation
    user_distances = sqrt(sum((user_positions - BS_pos).^2, 2));  % K×1
    
    % Vectorized path loss (3GPP UMi)
    fc_GHz = params.fc / 1e9;
    PL = zeros(K, 1);
    
    % LOS probability (vectorized)
    P_LOS = ones(K, 1);
    idx_far = user_distances > 18;
    P_LOS(idx_far) = 18./user_distances(idx_far) + ...
                     exp(-user_distances(idx_far)/36) .* (1 - 18./user_distances(idx_far));
    
    % Determine LOS/NLOS
    is_LOS = rand(K, 1) < P_LOS;
    
    % Vectorized path loss
    PL(is_LOS) = 32.4 + 21*log10(user_distances(is_LOS)) + 20*log10(fc_GHz);
    PL(~is_LOS) = 35.3*log10(user_distances(~is_LOS)) + 22.4 + 21.3*log10(fc_GHz);
    
    % Initialize channel matrix
    H_channel = zeros(K*N_ue, M);
    
    % Generate channel for each user (still need loop for different users)
    for k = 1:K
        % Check near/far field
        if user_distances(k) < params.near_field_boundary
            % Vectorized spherical steering (all M antennas at once)
            distances = sqrt(sum((antenna_positions - user_positions(k, :)).^2, 2));
            a_user = exp(-1j*2*pi*params.fc*distances/params.c);
        else
            % Vectorized planar steering
            d_vec = (user_positions(k, :) - BS_pos) / user_distances(k);
            k_vec = 2*pi/params.lambda * d_vec;
            
            % Vectorized phase calculation for all antennas
            phases = antenna_positions * k_vec';  % M×1
            a_user = exp(1j*phases);
        end
        
        % Normalize
        a_user = a_user / sqrt(M);
        
        % Add small-scale fading (Rayleigh)
        for n_ue = 1:N_ue
            h_small = (randn(1, M) + 1j*randn(1, M)) / sqrt(2);
            H_channel((k-1)*N_ue + n_ue, :) = a_user.' .* h_small * 10^(-PL(k)/20);
        end
    end
    
    % Channel info
    channel_info.path_loss_dB = PL;
    channel_info.near_field_users = user_distances < params.near_field_boundary;
    channel_info.LOS = is_LOS;
end