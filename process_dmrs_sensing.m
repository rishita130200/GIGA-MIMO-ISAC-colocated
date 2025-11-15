
function results = process_dmrs_sensing(echo_signal, dmrs_config, params)
    % PROCESS_DMRS_SENSING - Extract sensing from DMRS echoes
    %
    % Uses DMRS symbols for range-Doppler-angle estimation
    % Zero overhead since DMRS is mandatory for communication
    
    results = struct();
    
    % Extract DMRS symbols from echo
    dmrs_echoes = echo_signal(:, dmrs_config.symbols + 1);  % +1 for MATLAB
    
    % 1. Range processing (FFT across subcarriers)
    range_profile = fft(dmrs_echoes, params.Nfft, 1);
    range_bins = (0:params.Nfft-1) * params.c / (2*params.BW);
    
    % 2. Doppler processing (FFT across DMRS symbols)
    if length(dmrs_config.symbols) > 1
        doppler_profile = fftshift(fft(range_profile, [], 2), 2);
        doppler_bins = linspace(-params.SCS/2, params.SCS/2, size(doppler_profile, 2));
    else
        % Single DMRS - no Doppler resolution
        doppler_profile = range_profile;
        doppler_bins = 0;
    end
    
    % 3. 2D CFAR detection
    [detected_peaks, peak_indices] = cfar_2d(abs(doppler_profile).^2, 10, 2, 10);
    
    % Extract detected target parameters
    num_detected = size(peak_indices, 1);
    results.detected_ranges = zeros(num_detected, 1);
    results.detected_velocities = zeros(num_detected, 1);
    results.detected_angles = zeros(num_detected, 1);
    
    for t = 1:num_detected
        range_idx = peak_indices(t, 1);
        doppler_idx = peak_indices(t, 2);
        
        % Range estimation
        results.detected_ranges(t) = range_bins(range_idx);
        
        % Velocity estimation (from Doppler)
        if length(doppler_bins) > 1
            f_doppler = doppler_bins(doppler_idx);
            results.detected_velocities(t) = f_doppler * params.c / (2*params.fc);
        else
            results.detected_velocities(t) = 0;  % No Doppler resolution
        end
        
        % Angle estimation using MUSIC
        % Extract spatial samples at detected range-Doppler
        spatial_samples = echo_signal(:, dmrs_config.symbols + 1);
        results.detected_angles(t) = estimate_angle_music(spatial_samples, params);
    end
    
    % Store raw maps for visualization
    results.range_doppler_map = abs(doppler_profile).^2;
    results.range_bins = range_bins;
    results.doppler_bins = doppler_bins;
end

function [detected_peaks, peak_indices] = cfar_2d(map, guard_cells, train_cells, threshold_factor)
    % CFAR_2D - 2D Constant False Alarm Rate detector
    %
    % Simplified CA-CFAR for range-Doppler detection
    
    [Nr, Nd] = size(map);
    detected_peaks = [];
    peak_indices = [];
    
    for r = (guard_cells+train_cells+1):(Nr-guard_cells-train_cells-1)
        for d = (guard_cells+train_cells+1):(Nd-guard_cells-train_cells-1)
            % Cell under test
            CUT = map(r, d);
            
            % Training cells (excluding guard cells)
            r_train = [(r-guard_cells-train_cells):(r-guard_cells-1), ...
                      (r+guard_cells+1):(r+guard_cells+train_cells)];
            d_train = [(d-guard_cells-train_cells):(d-guard_cells-1), ...
                      (d+guard_cells+1):(d+guard_cells+train_cells)];
            
            % Noise estimate from training cells
            noise_level = mean(map(r_train, d));
            
            % Detection threshold
            threshold = threshold_factor * noise_level;
            
            % Detection decision
            if CUT > threshold
                detected_peaks = [detected_peaks; CUT];
                peak_indices = [peak_indices; r, d];
            end
        end
    end
end

function angle = estimate_angle_music(spatial_samples, params)
    % ESTIMATE_ANGLE_MUSIC - MUSIC algorithm for angle estimation
    %
    % Simplified 1D angle estimation
    
    % Spatial covariance matrix
    R = spatial_samples * spatial_samples';
    
    % Eigendecomposition
    [V, D] = eig(R);
    [~, idx] = sort(diag(D), 'descend');
    V = V(:, idx);
    
    % Noise subspace (assuming 1 target)
    num_sources = 1;
    Vn = V(:, num_sources+1:end);
    
    % MUSIC spectrum
    angles = -60:1:60;  % Search angles in degrees
    P_music = zeros(length(angles), 1);
    
    for idx = 1:length(angles)
        theta = angles(idx) * pi/180;
        
        % Steering vector for this angle
        a = planar_steering_upa(theta, pi/2, params);
        a = a(1:length(spatial_samples));  % Match dimensions
        
        % MUSIC spectrum
        P_music(idx) = 1 / (a' * (Vn * Vn') * a);
    end
    
    % Find peak
    [~, peak_idx] = max(abs(P_music));
    angle = angles(peak_idx);
end

function a_target = spherical_steering_target(target_pos, BS_pos, params)
    % Helper function for spherical steering to target
    
    M = params.M;
    a_target = zeros(M, 1);
    
    % Generate antenna positions
    idx = 1;
    for v = 1:params.M_v
        for h = 1:params.M_h
            x = (h - (params.M_h+1)/2) * params.d;
            y = (v - (params.M_v+1)/2) * params.d;
            ant_pos = BS_pos + [x, y, 0];
            
            % Distance from antenna to target
            r = norm(target_pos - ant_pos);
            
            % Spherical wave phase
            a_target(idx) = exp(-1j*2*pi*params.fc*r/params.c);
            idx = idx + 1;
        end
    end
    
    % Normalize
    a_target = a_target / norm(a_target);
end