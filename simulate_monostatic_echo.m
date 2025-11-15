%% SENSING PROCESSING FUNCTIONS - Monostatic Radar from DMRS/CSI-RS
% Extract sensing information from NR reference signal echoes

function echo_signal = simulate_monostatic_echo(tx_signal, targets, params)
    % SIMULATE_MONOSTATIC_ECHO - Generate radar echoes from targets
    %
    % Monostatic: TX and RX at same location (BS)
    % Models path loss, RCS, Doppler, and delays
    
    [M, N_symbols] = size(tx_signal);
    echo_signal = zeros(size(tx_signal));
    
    % CORRECT OFDM symbol duration
    T_symbol = (params.Nfft + params.Ncp) / params.fs;
    
    % Generate echo for each target
    for t = 1:targets.num
        % Target parameters
        R = targets.range(t);
        v = targets.velocity(t);
        theta = targets.angle(t) * pi/180;
        RCS_dBsm = targets.RCS(t);
        RCS_m2 = 10^(RCS_dBsm/10);
        
        % Radar equation for monostatic case
        % Pr = Pt * G^2 * λ^2 * σ / ((4π)^3 * R^4)
        Pt = params.P_tx;
        G = params.M;  % Array gain
        lambda = params.lambda;
        path_loss_radar = ((4*pi)^3 * R^4) / (G^2 * lambda^2 * RCS_m2);
        
        % Echo amplitude
        echo_amp = sqrt(Pt / path_loss_radar);
        
        % Time delay (round-trip)
        tau = 2 * R / params.c;
        delay_samples = round(tau * params.fs);
        
        % Doppler shift (monostatic: f_d = 2*v*fc/c)
        f_doppler = 2 * v * params.fc / params.c;
        
        % DEBUG: Print target parameters
        fprintf('\n=== DEBUG: ECHO GENERATION (Target %d) ===\n', t);
        fprintf('Velocity: %.1f m/s\n', v);
        fprintf('Calculated Doppler: %.1f Hz\n', f_doppler);
        fprintf('Symbol duration: %.3f μs\n', T_symbol*1e6);
        
        % Generate steering vector for target direction
        if R < params.near_field_boundary
            % Near-field steering
            target_pos = R * [cos(theta), sin(theta), 0];
            BS_pos = [0, 0, 30];
            a_target = spherical_steering_target(target_pos, BS_pos, params);
        else
            % Far-field steering
            a_target = planar_steering_upa(theta, pi/2, params);
        end
        
        % Apply delay, Doppler, and spatial signature
        for sym = 1:N_symbols
            % CORRECTED: Time for this symbol using proper OFDM timing
            t_sym = (sym-1) * T_symbol;  % Start from 0
            
            % Doppler phase rotation
            doppler_phase = exp(1j*2*pi*f_doppler*t_sym);
            
            % Delayed and Doppler-shifted echo
            if delay_samples < M
                echo_contribution = echo_amp * doppler_phase * ...
                    a_target * sum(tx_signal(:, sym));
                
                % Add to echo signal (simplified - ignoring exact delay)
                echo_signal(:, sym) = echo_signal(:, sym) + echo_contribution;
            end
        end
    end
    
    % Add noise
    noise = sqrt(params.noise_power/2) * (randn(size(echo_signal)) + ...
            1j*randn(size(echo_signal)));
    echo_signal = echo_signal + noise;
end

function echo_clean = apply_full_duplex_sic(echo_signal, tx_signal, params)
    % APPLY_FULL_DUPLEX_SIC - Full-duplex self-interference cancellation
    %
    % Two-stage SIC: analog + digital
    % Based on "Full Duplex Radios", Bharadia et al., SIGCOMM 2013
    
    % Stage 1: Analog cancellation (RF domain)
    % Models circulator/directional coupler isolation
    analog_isolation = 10^(params.SIC_analog_dB/10);
    residual_si = tx_signal / analog_isolation;
    
    echo_after_analog = echo_signal - residual_si;
    
    % Stage 2: Digital cancellation (baseband)
    % Adaptive filter to estimate and cancel residual SI
    
    % Estimate SI channel (simplified - using direct subtraction)
    % In practice, this would use adaptive filtering (LMS/RLS)
    digital_isolation = 10^(params.SIC_digital_dB/10);
    
    % Simple model: additional cancellation in digital domain
    residual_si_digital = residual_si / digital_isolation;
    
    echo_clean = echo_after_analog - residual_si_digital;
    
    % Total SIC achieved
    total_sic = params.SIC_analog_dB + params.SIC_digital_dB;
    
    % Residual SI power (for monitoring)
    si_power_original = norm(tx_signal, 'fro')^2;
    si_power_residual = norm(tx_signal, 'fro')^2 * 10^(total_sic/10);
    
    % Ensure we don't over-cancel
    if si_power_residual < eps
        si_power_residual = eps;
    end
end