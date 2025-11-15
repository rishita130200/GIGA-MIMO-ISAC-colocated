%% ENHANCED SUB-BAND FULL-DUPLEX SIC WITH DISTORTION MODELING
% Implements frequency-selective SIC and nonlinear distortion correction
% Aligned with Qualcomm's Giga-MIMO research emphasis

function [echo_clean, sic_performance] = apply_subband_fullduplex_sic(echo_signal, tx_signal, params)
    % APPLY_SUBBAND_FULLDUPLEX_SIC - Frequency-selective SIC with distortion
    %
    % Features:
    % - Sub-band specific SIC parameters
    % - Nonlinear PA distortion modeling
    % - Receiver IQ imbalance compensation
    % - Adaptive digital cancellation per sub-band

    % -------------------------------------------------------------
    % 0) HANDLE INPUT DIMENSIONS (TIME-DOMAIN vs FREQ-DOMAIN)
    % -------------------------------------------------------------
    dims = size(echo_signal);
    if numel(dims) == 2
        % 2-D input: assume time-domain [M x Ns]
        M         = dims(1);
        N_symbols = 1;                   % FIX: treat as single "OFDM symbol"
        Nsc       = params.Nfft;        % frequency bins

        % FFT along time/sample dimension (2nd dim)
        echo_tmp = fft(echo_signal, params.Nfft, 2);
        tx_tmp   = fft(tx_signal,   params.Nfft, 2);

        % Lift to 3-D: [M x 1 x Nsc]
        echo_freq         = zeros(M, N_symbols, Nsc);
        tx_freq           = zeros(M, N_symbols, Nsc);
        echo_freq(:,1,:)  = echo_tmp;
        tx_freq(:,1,:)    = tx_tmp;

    else
        % 3-D input: assume already frequency-domain [M x N_symbols x Nsc]
        [M, N_symbols, Nsc] = size(echo_signal);
        echo_freq = echo_signal;
        tx_freq   = tx_signal;
    end

    % Initialize output
    echo_clean       = zeros(M, N_symbols, Nsc);
    sic_performance  = struct();

    %% 1. TRANSMITTER NONLINEARITY MODEL (Rapp Model)
    % PA nonlinearity before transmission
    p_sat    = 1;  % Saturation power
    p_smooth = 3;  % Smoothness factor

    % Apply PA distortion to TX signal
    tx_distorted = zeros(size(tx_freq));
    for sc = 1:Nsc
        for m = 1:M
            tx_sc   = squeeze(tx_freq(m, :, sc));       % [1 x N_symbols] row
            tx_amp  = abs(tx_sc);
            tx_phase = angle(tx_sc);

            % Rapp model AM-AM distortion
            g_rapp = tx_amp ./ (1 + (tx_amp/p_sat).^(2*p_smooth)).^(1/(2*p_smooth));

            % AM-PM distortion
            phi_distort = 0.1 * (tx_amp/p_sat).^2;  % Simple model

            tx_distorted(m, :, sc) = g_rapp .* exp(1j*(tx_phase + phi_distort));
        end
    end

    %% 2. SUB-BAND SPECIFIC ANALOG SIC
    % Different isolation per frequency sub-band
    num_subbands    = 10;                       % Divide spectrum into sub-bands
    sc_per_subband  = max(1, floor(Nsc / num_subbands));  % FIX: avoid 0

    % Frequency-dependent analog isolation (models frequency selectivity)
    analog_isolation_db = zeros(Nsc, 1);
    for sb = 1:num_subbands
        sc_start = (sb-1)*sc_per_subband + 1;
        sc_end   = min(sb*sc_per_subband, Nsc);

        % Center sub-bands have better isolation
        deviation = abs(sb - num_subbands/2) / (num_subbands/2);

        % FIX: allow params.SIC_analog_dB to be given as positive or negative
        base_iso_db = params.SIC_analog_dB;
        if base_iso_db < 0
            base_iso_db = -base_iso_db;
        end

        analog_isolation_db(sc_start:sc_end) = base_iso_db - 10*deviation;
    end

    % Apply frequency-selective analog cancellation
    residual_si_analog = zeros(size(echo_freq));
    for sc = 1:Nsc
        isolation_lin = 10^(-analog_isolation_db(sc)/10);  % FIX: dB→linear attenuation
        residual_si_analog(:,:,sc) = tx_distorted(:,:,sc) * isolation_lin;
    end

    echo_after_analog = echo_freq - residual_si_analog;

    %% 3. RECEIVER IQ IMBALANCE MODEL
    % I/Q imbalance parameters
    gain_imbalance  = 0.05;              % 5% gain imbalance
    phase_imbalance = 3 * pi/180;        % 3 degrees phase imbalance

    % Apply IQ imbalance to received signal
    echo_iq_distorted = zeros(size(echo_after_analog));
    G = [1, 0;
         -sin(phase_imbalance), (1+gain_imbalance)*cos(phase_imbalance)];

    for sc = 1:Nsc
        for m = 1:M
            I = real(echo_after_analog(m, :, sc));
            Q = imag(echo_after_analog(m, :, sc));

            IQ_distorted = G * [I; Q];
            echo_iq_distorted(m, :, sc) = IQ_distorted(1, :) + 1j*IQ_distorted(2, :);
        end
    end

    %% 4. ADAPTIVE DIGITAL SIC PER SUB-BAND
    % Different digital cancellation per sub-band
    digital_isolation_db = zeros(Nsc, 1);
    h_si_estimate        = zeros(M, M, num_subbands);  % SI channel estimate

    % FIX: same absolute-dB handling for digital SIC
    base_dig_db = params.SIC_digital_dB;
    if base_dig_db < 0
        base_dig_db = -base_dig_db;
    end

    for sb = 1:num_subbands
        sc_start = (sb-1)*sc_per_subband + 1;
        sc_end   = min(sb*sc_per_subband, Nsc);

        % Estimate SI channel for this sub-band using pilots (simplified)
        for m1 = 1:min(M, 4)  % Limit to reduce complexity
            for m2 = 1:min(M, 4)
                tx_sb = squeeze(tx_distorted(m1, :, sc_start:sc_end));
                rx_sb = squeeze(echo_iq_distorted(m2, :, sc_start:sc_end));

                h_si_estimate(m2, m1, sb) = mean(rx_sb(:) .* conj(tx_sb(:))) / ...
                                            (mean(abs(tx_sb(:)).^2) + 1e-12);
            end
        end

        digital_isolation_db(sc_start:sc_end) = base_dig_db - 5*rand();

        for sc = sc_start:sc_end
            isolation_lin = 10^(-digital_isolation_db(sc)/10);

            % Adaptive cancellation using channel estimate
            si_estimate = zeros(M, N_symbols);
            for m1 = 1:min(M, 4)
                for m2 = 1:min(M, 4)
                    si_estimate(m2, :) = si_estimate(m2, :) + ...
                        h_si_estimate(m2, m1, sb) * squeeze(tx_distorted(m1, :, sc));
                end
            end

            echo_clean(:, :, sc) = echo_iq_distorted(:, :, sc) - si_estimate * isolation_lin;
        end
    end

    %% 5. DIGITAL PREDISTORTION (DPD) COMPENSATION
    % Post-processing DPD to compensate for TX nonlinearity

    dpd_coeffs = train_dpd_model(tx_distorted(:), tx_freq(:));

    for sc = 1:Nsc
        for m = 1:M
            echo_clean(m, :, sc) = apply_dpd(squeeze(echo_clean(m, :, sc)), dpd_coeffs);
        end
    end

    %% 6. RESIDUAL NOISE FLOOR
    noise_floor = 1e-10 * (randn(size(echo_clean)) + 1j*randn(size(echo_clean)));
    echo_clean  = echo_clean + noise_floor;

    %% 7. PERFORMANCE METRICS
    sic_achieved = zeros(num_subbands, 1);
    for sb = 1:num_subbands
        sc_start = (sb-1)*sc_per_subband + 1;
        sc_end   = min(sb*sc_per_subband, Nsc);

        si_power_original = mean(abs(tx_freq(:,:,sc_start:sc_end)).^2, 'all');
        si_power_residual = mean(abs(echo_clean(:,:,sc_start:sc_end) - ...
                                     echo_freq(:,:,sc_start:sc_end)).^2, 'all');
        sic_achieved(sb)  = 10*log10((si_power_original + 1e-15) / ...
                                     (si_power_residual + 1e-15));
    end

    % Store performance metrics
    sic_performance.subband_sic_db      = sic_achieved;
    sic_performance.avg_sic_db          = mean(sic_achieved);
    sic_performance.analog_isolation_db = analog_isolation_db;
    sic_performance.digital_isolation_db= digital_isolation_db;
    sic_performance.pa_distortion_level = 10*log10(mean(abs(tx_distorted(:) - tx_freq(:)).^2) + 1e-15);
    sic_performance.iq_imbalance_level  = [gain_imbalance, phase_imbalance*180/pi];

    % Convert back to time domain if original input was time-domain
    if numel(size(echo_signal)) == 2
        % Sum across subcarriers → time-domain per antenna
        echo_td = ifft(squeeze(echo_clean(:,1,:)), params.Nfft, 2);
        echo_clean = echo_td;  % [M x Nfft]
    end

    fprintf('\n=== SUB-BAND FULL-DUPLEX SIC PERFORMANCE ===\n');
    fprintf('Average SIC achieved: %.1f dB\n', sic_performance.avg_sic_db);
    fprintf('PA distortion: %.1f dB\n', sic_performance.pa_distortion_level);
    fprintf('IQ imbalance: %.1f%% gain, %.1f° phase\n', ...
        gain_imbalance*100, phase_imbalance*180/pi);
    fprintf('Sub-band SIC variation: %.1f–%.1f dB\n', ...
        min(sic_achieved), max(sic_achieved));
    fprintf('============================================\n\n');
end


%% HELPER FUNCTIONS

function dpd_coeffs = train_dpd_model(y_distorted, x_original)
    % TRAIN_DPD_MODEL - Train digital predistortion coefficients
    % Using polynomial model for simplicity
    
    % Limit samples for training
    N_train = min(1000, length(x_original));
    x = x_original(1:N_train);
    y = y_distorted(1:N_train);
    
    % Polynomial order
    K = 5;  % Order
    
    % Build basis functions
    Phi = zeros(N_train, K);
    for k = 1:K
        Phi(:, k) = x .* abs(x).^(k-1);
    end
    
    % Least squares solution
    dpd_coeffs = (Phi' * Phi + 0.01*eye(K)) \ (Phi' * y);
end

function y_compensated = apply_dpd(y, dpd_coeffs)
    % APPLY_DPD - Apply digital predistortion
    
    K = length(dpd_coeffs);
    y_compensated = zeros(size(y));
    
    for k = 1:K
        y_compensated = y_compensated + dpd_coeffs(k) * y .* abs(y).^(k-1);
    end
end

%% TEST FUNCTION
function test_subband_sic()
    % Test the sub-band SIC implementation
    
    % Setup parameters
    params.fc = 13e9;
    params.BW = 500e6;
    params.Nfft = 2048;
    params.Nsc = 2000;
    params.SCS = 240e3;
    params.fs = params.SCS * params.Nfft;
    params.SIC_analog_dB = -40;
    params.SIC_digital_dB = -65;
    params.M = 64;  % Reduced for testing
    
    % Generate test signals
    N_symbols = 14;
    tx_signal = (randn(params.M, N_symbols) + 1j*randn(params.M, N_symbols))/sqrt(2);
    
    % Add echo with SI
    echo_signal = 100 * tx_signal;  % Strong self-interference
    echo_signal = echo_signal + 0.01*(randn(size(tx_signal)) + 1j*randn(size(tx_signal)));
    
    % Apply sub-band SIC
    [echo_clean, performance] = apply_subband_fullduplex_sic(echo_signal, tx_signal, params);
    
    % Verify performance
    fprintf('Test completed. Average SIC: %.1f dB\n', performance.avg_sic_db);
end