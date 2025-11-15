%% GIGA-MIMO DEVICE ARRAYS - UPLINK WITH MULTIPLE TX ANTENNAS
% Models smartphones/devices with 4+ Tx antennas per Qualcomm vision
% Includes device-side analog beamforming and uplink coverage evaluation

function [H_uplink, W_device, performance] = gigamimo_device_arrays(params, user_positions, BS_position)
    % GIGAMIMO_DEVICE_ARRAYS - Model uplink with multi-antenna devices
    %
    % Features:
    % - 4+ Tx antennas per device (smartphone/tablet)
    % - Device-side analog beamforming
    % - Uplink spatial multiplexing
    % - Power-limited device constraints
    % - Beam alignment protocols
    
    %% DEVICE CONFIGURATION
    device_params = struct();
    device_params.N_tx = 4;           % Tx antennas per device (Qualcomm spec)
    device_params.N_rx = 2;           % Rx antennas per device
    device_params.array_type = 'linear';  % Linear array for smartphones
    device_params.spacing = params.lambda/2;
    device_params.P_tx_max_dBm = 23;  % Max device power (23 dBm)
    device_params.P_tx_max = 10^((device_params.P_tx_max_dBm-30)/10);
    device_params.form_factor = 'smartphone';  % or 'tablet', 'laptop', 'cpe'
    
    K = params.K;  % Number of devices
    M = params.M;  % BS antennas
    
    fprintf('=== GIGA-MIMO DEVICE ARRAY CONFIGURATION ===\n');
    fprintf('Devices: %d\n', K);
    fprintf('Antennas per device: %d Tx, %d Rx\n', ...
        device_params.N_tx, device_params.N_rx);
    fprintf('Device type: %s\n', device_params.form_factor);
    fprintf('Max device power: %d dBm\n', device_params.P_tx_max_dBm);
    fprintf('=============================================\n\n');
    
    %% 1. GENERATE DEVICE ANTENNA POSITIONS
    device_antennas = cell(K, 1);
    
    for k = 1:K
        % Device orientation (random for now)
        theta_device = 2*pi*rand();  % Random orientation
        
        % Generate antenna positions based on form factor
        switch device_params.form_factor
            case 'smartphone'
                % Linear array along phone edge
                device_antennas{k} = generate_smartphone_array(user_positions(k, :), ...
                    theta_device, device_params);
                
            case 'tablet'
                % 2x2 array in tablet corners
                device_antennas{k} = generate_tablet_array(user_positions(k, :), ...
                    theta_device, device_params);
                
            case 'laptop'
                % Distributed around screen bezel
                device_antennas{k} = generate_laptop_array(user_positions(k, :), ...
                    theta_device, device_params);
                
            case 'cpe'
                % Customer Premise Equipment - small UPA
                device_antennas{k} = generate_cpe_array(user_positions(k, :), ...
                    theta_device, device_params);
        end
    end
    
    %% 2. UPLINK CHANNEL GENERATION (Device to BS)
    % H_uplink: M × (K*N_tx) channel matrix
    H_uplink = zeros(M, K * device_params.N_tx);
    
    for k = 1:K
        for n = 1:device_params.N_tx
            % Device antenna n position
            device_ant_pos = device_antennas{k}(n, :);
            
            % Distance to BS
            d_3D = norm(device_ant_pos - BS_position);
            
            % Generate channel from device antenna to all BS antennas
            if d_3D < params.near_field_boundary
                % Near-field channel
                h_kn = generate_nearfield_channel(device_ant_pos, BS_position, params);
            else
                % Far-field channel
                h_kn = generate_farfield_channel(device_ant_pos, BS_position, params);
            end
            
            % Add small-scale fading
            h_kn = h_kn .* (randn(M, 1) + 1j*randn(M, 1))/sqrt(2);
            
            % Path loss (uplink specific)
            PL_uplink = calculate_uplink_pathloss(d_3D, params);
            h_kn = h_kn * 10^(-PL_uplink/20);
            
            % Store in channel matrix
            col_idx = (k-1)*device_params.N_tx + n;
            H_uplink(:, col_idx) = h_kn;
        end
    end
    
    %% 3. DEVICE-SIDE ANALOG BEAMFORMING
    % Design analog beamformers for each device
    W_device = zeros(device_params.N_tx, K);  % One beam per device
    
    for k = 1:K
        % Get device's channel
        h_k = H_uplink(:, (k-1)*device_params.N_tx + (1:device_params.N_tx));
        
        % Design device beamformer (phase-only for analog)
        w_k = design_device_beamformer(h_k, device_params, params);
        W_device(:, k) = w_k;
    end
    
    %% 4. BEAM ALIGNMENT PROTOCOL
    % Simulate beam training/alignment between device and BS
    beam_alignment = struct();
    
    for k = 1:K
        fprintf('Device %d beam alignment:\n', k);
        
        % Device beam codebook (simplified)
        num_beams = 8;  % 8 beam directions
        beam_codebook = generate_beam_codebook(device_params.N_tx, num_beams);
        
        % Sweep and find best beam pair
        rsrp_measurements = zeros(num_beams, 1);
        
        for b = 1:num_beams
            % Device uses beam b
            w_test = beam_codebook(:, b);
            
            % Effective channel with this beam
            h_k = H_uplink(:, (k-1)*device_params.N_tx + (1:device_params.N_tx));
            h_eff = h_k * w_test;
            
            % RSRP (Reference Signal Received Power)
            rsrp_measurements(b) = norm(h_eff)^2;
        end
        
        % Select best beam
        [best_rsrp, best_beam_idx] = max(rsrp_measurements);
        beam_alignment.device(k).best_beam = best_beam_idx;
        beam_alignment.device(k).rsrp_dBm = 10*log10(best_rsrp) + 30;
        
        fprintf('  Best beam: %d, RSRP: %.1f dBm\n', ...
            best_beam_idx, beam_alignment.device(k).rsrp_dBm);
    end
    
    %% 5. UPLINK SPATIAL MULTIPLEXING
    % Multiple streams from capable devices
    spatial_config = determine_spatial_config(H_uplink, device_params, params);
    
    fprintf('\n--- UPLINK SPATIAL MULTIPLEXING ---\n');
    for k = 1:K
        fprintf('Device %d: %d spatial stream(s)\n', ...
            k, spatial_config.streams_per_device(k));
    end
    
    %% 6. POWER CONTROL
    % Fractional power control for uplink
    power_control = uplink_power_control(H_uplink, device_params, params);
    
    % Apply power control to device precoders
    for k = 1:K
        W_device(:, k) = W_device(:, k) * sqrt(power_control.tx_power(k));
    end
    
    %% 7. UPLINK PERFORMANCE EVALUATION
    performance = evaluate_uplink_performance(H_uplink, W_device, device_params, params);
    
    fprintf('\n=== UPLINK PERFORMANCE SUMMARY ===\n');
    fprintf('Aggregate uplink throughput: %.2f Gbps\n', performance.total_throughput_gbps);
    fprintf('Average device throughput: %.1f Mbps\n', performance.avg_device_throughput_mbps);
    fprintf('Spectral efficiency: %.2f bps/Hz\n', performance.spectral_efficiency);
    fprintf('Coverage (SINR > 0 dB): %.1f%%\n', performance.coverage_percentage);
    fprintf('Multi-user efficiency: %.1f%%\n', performance.mu_efficiency);
    fprintf('==================================\n\n');
    
    %% 8. STORE RESULTS
    performance.beam_alignment = beam_alignment;
    performance.spatial_config = spatial_config;
    performance.power_control = power_control;
    performance.device_params = device_params;
end

%% HELPER FUNCTIONS

function ant_positions = generate_smartphone_array(user_pos, orientation, device_params)
    % Linear array along phone edge
    N = device_params.N_tx;
    d = device_params.spacing;
    
    ant_positions = zeros(N, 3);
    for n = 1:N
        offset = (n - (N+1)/2) * d;
        ant_positions(n, :) = user_pos + [offset*cos(orientation), ...
                                          offset*sin(orientation), 0];
    end
end

function ant_positions = generate_tablet_array(user_pos, orientation, device_params)
    % 2x2 array in tablet corners
    ant_positions = zeros(4, 3);
    tablet_size = 0.2;  % 20cm diagonal
    
    corners = [-1 -1; 1 -1; 1 1; -1 1] * tablet_size/2;
    for n = 1:4
        rot_corner = [cos(orientation) -sin(orientation); 
                     sin(orientation) cos(orientation)] * corners(n, :)';
        ant_positions(n, :) = user_pos + [rot_corner', 0];
    end
end

function ant_positions = generate_laptop_array(user_pos, orientation, device_params)
    % Distributed around screen bezel
    N = device_params.N_tx;
    ant_positions = zeros(N, 3);
    
    % Place antennas around rectangle
    laptop_width = 0.3;  % 30cm
    laptop_height = 0.2; % 20cm
    
    perimeter_positions = [linspace(-laptop_width/2, laptop_width/2, N/2), ...
                          linspace(-laptop_width/2, laptop_width/2, N/2);
                          ones(1, N/2)*laptop_height/2, ...
                          -ones(1, N/2)*laptop_height/2];
    
    for n = 1:N
        idx = min(n, size(perimeter_positions, 2));
        rot_pos = [cos(orientation) -sin(orientation); 
                  sin(orientation) cos(orientation)] * perimeter_positions(:, idx);
        ant_positions(n, :) = user_pos + [rot_pos', 0];
    end
end

function ant_positions = generate_cpe_array(user_pos, orientation, device_params)
    % Small UPA for fixed CPE
    N = device_params.N_tx;
    N_h = 2;
    N_v = ceil(N/N_h);
    d = device_params.spacing;
    
    ant_positions = zeros(N, 3);
    idx = 1;
    for v = 1:N_v
        for h = 1:N_h
            if idx <= N
                offset = [(h-(N_h+1)/2)*d, 0, (v-(N_v+1)/2)*d];
                ant_positions(idx, :) = user_pos + offset;
                idx = idx + 1;
            end
        end
    end
end

function h = generate_nearfield_channel(device_pos, BS_pos, params)
    % Near-field spherical wave channel
    M = params.M;
    h = zeros(M, 1);
    
    % Generate BS antenna positions
    idx = 1;
    for v = 1:params.M_v
        for h_idx = 1:params.M_h
            ant_offset = [(h_idx-(params.M_h+1)/2)*params.d, ...
                         (v-(params.M_v+1)/2)*params.d, 0];
            ant_pos = BS_pos + ant_offset;
            
            r = norm(device_pos - ant_pos);
            h(idx) = exp(-1j*2*pi*params.fc*r/params.c);
            idx = idx + 1;
        end
    end
    
    h = h / sqrt(M);
end

function h = generate_farfield_channel(device_pos, BS_pos, params)
    % Far-field planar wave channel
    M = params.M;
    
    % Direction from BS to device
    d_vec = device_pos - BS_pos;
    d_norm = norm(d_vec);
    theta = atan2(d_vec(2), d_vec(1));
    phi = atan2(d_vec(3), sqrt(d_vec(1)^2 + d_vec(2)^2));
    
    % Generate steering vector
    h = planar_steering_upa_helper(theta, phi, params);
end

function PL = calculate_uplink_pathloss(distance, params)
    % Uplink-specific path loss (accounting for lower device power)
    fc_GHz = params.fc / 1e9;
    
    % UMi model with device-specific adjustments
    PL_base = 32.4 + 21*log10(distance) + 20*log10(fc_GHz);
    
    % Additional loss for body/hand effects
    body_loss = 3;  % 3 dB typical body loss
    
    PL = PL_base + body_loss;
end

function w = design_device_beamformer(H_device, device_params, params)
    % Design analog beamformer for device
    % H_device: M × N_tx channel from this device to BS
    
    % SVD-based approach
    [~, ~, V] = svd(H_device);
    
    % Take dominant right singular vector
    w = V(:, 1);
    
    % Apply phase-only constraint (analog beamforming)
    w = exp(1j * angle(w));
    
    % Power normalization
    w = w / sqrt(device_params.N_tx);
end

function codebook = generate_beam_codebook(N_ant, num_beams)
    % Generate DFT-based beam codebook
    codebook = zeros(N_ant, num_beams);
    
    for b = 1:num_beams
        theta = 2*pi*(b-1)/num_beams - pi;
        for n = 1:N_ant
            codebook(n, b) = exp(1j*pi*(n-1)*sin(theta));
        end
        codebook(:, b) = codebook(:, b) / sqrt(N_ant);
    end
end

function config = determine_spatial_config(H_uplink, device_params, params)
    % Determine spatial multiplexing configuration
    
    K = params.K;
    config.streams_per_device = ones(K, 1);  % Default: 1 stream per device
    
    % Check channel rank for each device
    for k = 1:K
        H_k = H_uplink(:, (k-1)*device_params.N_tx + (1:device_params.N_tx));
        
        % Compute effective rank
        [~, S, ~] = svd(H_k);
        singular_values = diag(S);
        
        % Count significant singular values
        threshold = max(singular_values) * 0.1;
        rank_k = sum(singular_values > threshold);
        
        % Determine streams (limited by device antennas)
        config.streams_per_device(k) = min(rank_k, device_params.N_tx);
    end
    
    config.total_streams = sum(config.streams_per_device);
end

function pc = uplink_power_control(H_uplink, device_params, params)
    % Fractional power control for uplink
    
    K = params.K;
    pc.tx_power = zeros(K, 1);
    
    % Target received power
    P0 = -80;  % dBm
    alpha = 0.8;  % Fractional factor
    
    for k = 1:K
        % Channel gain for device k
        H_k = H_uplink(:, (k-1)*device_params.N_tx + (1:device_params.N_tx));
        channel_gain_db = 10*log10(norm(H_k, 'fro')^2);
        
        % Calculate required TX power
        PL = -channel_gain_db;  % Approximate path loss
        P_tx_dbm = P0 + alpha*PL;
        
        % Limit to device max power
        P_tx_dbm = min(P_tx_dbm, device_params.P_tx_max_dBm);
        
        pc.tx_power(k) = 10^((P_tx_dbm-30)/10);
    end
    
    pc.P0 = P0;
    pc.alpha = alpha;
end

function perf = evaluate_uplink_performance(H_uplink, W_device, device_params, params)
    % Evaluate uplink system performance
    
    K = params.K;
    
    % Effective uplink channel after device beamforming
    H_eff = zeros(params.M, K);
    for k = 1:K
        H_k = H_uplink(:, (k-1)*device_params.N_tx + (1:device_params.N_tx));
        H_eff(:, k) = H_k * W_device(:, k);
    end
    
    % BS receiver (MRC or MMSE)
    G_rx = H_eff' / (H_eff * H_eff' + params.noise_power * eye(params.M));
    
    % SINR calculation
    SINR = zeros(K, 1);
    rates = zeros(K, 1);
    
    for k = 1:K
        % Signal power
        signal = abs(G_rx(k, :) * H_eff(:, k))^2;
        
        % Interference
        interference = 0;
        for j = [1:k-1, k+1:K]
            interference = interference + abs(G_rx(k, :) * H_eff(:, j))^2;
        end
        
        % SINR
        SINR(k) = signal / (interference + params.noise_power);
        rates(k) = log2(1 + SINR(k));
    end
    
    % Performance metrics
    perf.SINR_per_device = SINR;
    perf.rate_per_device = rates;
    perf.total_throughput_gbps = sum(rates) * params.BW / 1e9;
    perf.avg_device_throughput_mbps = mean(rates) * params.BW / 1e6;
    perf.spectral_efficiency = sum(rates);
    perf.coverage_percentage = 100 * sum(10*log10(SINR) > 0) / K;
    
    % Multi-user efficiency
    sum_rate_mu = sum(rates);
    sum_rate_su = log2(1 + norm(H_eff, 'fro')^2 / params.noise_power);
    perf.mu_efficiency = 100 * sum_rate_mu / sum_rate_su;
end

function a = planar_steering_upa_helper(theta, phi, params)
    % Helper function for steering vector
    M_h = params.M_h;
    M_v = params.M_v;
    d = params.d;
    lambda = params.lambda;
    
    kx = 2*pi/lambda * sin(phi) * cos(theta);
    ky = 2*pi/lambda * sin(phi) * sin(theta);
    
    a = zeros(M_h * M_v, 1);
    idx = 1;
    
    for v = 1:M_v
        for h = 1:M_h
            x = (h - (M_h+1)/2) * d;
            y = (v - (M_v+1)/2) * d;
            a(idx) = exp(1j*(kx*x + ky*y));
            idx = idx + 1;
        end
    end
    
    a = a / sqrt(M_h * M_v);
end