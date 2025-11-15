function [H_est, H_err, overhead_percent] = channel_estimation_realistic(H_true, params, dmrs_config)
    % CHANNEL_ESTIMATION_REALISTIC - Imperfect CSI with pilot overhead
    
    [K_total, M] = size(H_true);
    K = params.K;
    
    % Pilot overhead calculation
    tau_p = K;  % Orthogonal pilots
    tau_c = params.symbols_per_slot * params.slots_per_frame;
    overhead_percent = (tau_p / tau_c) * 100;
    
    fprintf('Channel Estimation Overhead: %.1f%% (τp=%d, τc=%d)\n', ...
        overhead_percent, tau_p, tau_c);
    
    % Channel estimation with controlled error
    SNR_pilot = 20;  % 20 dB pilot SNR (realistic)
    
    H_est = zeros(size(H_true));
    
    for k = 1:K_total
        % Add estimation error based on pilot SNR
        error_var = norm(H_true(k, :))^2 / (M * 10^(SNR_pilot/10));
        error = sqrt(error_var/2) * (randn(1, M) + 1j*randn(1, M));
        
        % Estimated channel = true + error
        H_est(k, :) = H_true(k, :) + error;
    end
    
    % Channel estimation error
    H_err = H_true - H_est;
    
    % FIX: Correct NMSE calculation (should be negative in dB)
    nmse = norm(H_err, 'fro')^2 / norm(H_true, 'fro')^2;
    fprintf('Channel NMSE: %.2f dB\n', 10*log10(nmse));
end