function [echo_compensated, doppler_estimates] = doppler_compensation(echo_signal, params)
    % DOPPLER_COMPENSATION - Compensate for target motion
    % Based on: Richards, "Fundamentals of Radar Signal Processing", Ch. 5
    
    [M, N_symbols] = size(echo_signal);
    
    % Doppler estimation using FFT across symbols
    doppler_fft = fftshift(fft(echo_signal, [], 2), 2);
    
    % Find peaks (targets)
    doppler_profile = mean(abs(doppler_fft).^2, 1);
    [peaks, locs] = findpeaks(doppler_profile, 'MinPeakHeight', ...
        max(doppler_profile)*0.1, 'NPeaks', 5);
    
    % CORRECT: Doppler frequency axis using FFT bin frequencies
    T_symbol = (params.Nfft + params.Ncp) / params.fs;  % Symbol duration with CP
    f_sampling = 1 / T_symbol;  % Doppler sampling rate = 224.2 kHz
    
    % FFT frequency bins (MATLAB convention after fftshift)
    if mod(N_symbols, 2) == 0
        % Even number of points
        doppler_bins = (-(N_symbols/2):(N_symbols/2-1)) * (f_sampling/N_symbols);
    else
        % Odd number of points
        doppler_bins = (-(N_symbols-1)/2:(N_symbols-1)/2) * (f_sampling/N_symbols);
    end
    
    doppler_estimates = doppler_bins(locs);
    
    fprintf('\n=== DEBUG: DOPPLER DETECTION ===\n');
    fprintf('Symbol duration: %.3f μs\n', T_symbol*1e6);
    fprintf('Doppler sampling rate: %.1f kHz\n', f_sampling/1e3);
    fprintf('Frequency resolution: %.1f kHz\n', (f_sampling/N_symbols)/1e3);
    fprintf('Doppler axis range: ±%.1f kHz\n', f_sampling/2e3);
    fprintf('Peak bin indices: [%s]\n', num2str(locs));
    fprintf('Peak bin frequencies: [%s] kHz\n', num2str(doppler_bins(locs)/1e3));
    fprintf('Detected %d moving targets\n', length(doppler_estimates));
    
    % Compensate each detected Doppler
    echo_compensated = echo_signal;
    
    for d = 1:length(doppler_estimates)
        f_d = doppler_estimates(d);
        v_est = f_d * params.c / (2*params.fc);
        
        fprintf('Target %d: Doppler=%.1f Hz, Velocity=%.1f m/s\n', ...
            d, f_d, v_est);
        
        % Compensate phase rotation using correct time vector
        t = (0:N_symbols-1) * T_symbol;
        phase_comp = exp(-1j*2*pi*f_d*t);
        
        % Apply compensation
        echo_compensated = echo_compensated .* repmat(phase_comp, M, 1);
    end
    
    fprintf('Doppler compensation complete\n');
end