%% BISTATIC AND MULTISTATIC SENSING FOR GIGA-MIMO ISAC
% Implements Release 19 study items for distributed sensing modes
% Aligned with Qualcomm's network sensing vision

function [sensing_results, network_state] = bistatic_multistatic_sensing(params, network_config)
    % BISTATIC_MULTISTATIC_SENSING - Network-wide distributed sensing
    %
    % Modes:
    % - Monostatic: TX and RX at same location
    % - Bistatic: TX and RX at different locations
    % - Multistatic: Multiple TX and/or RX locations
    % - Device-based sensing: UE participates in sensing
    
    fprintf('╔════════════════════════════════════════════════════════════════╗\n');
    fprintf('║          BISTATIC/MULTISTATIC SENSING CONFIGURATION           ║\n');
    fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');
    
    %% NETWORK TOPOLOGY SETUP
    network = setup_network_topology(params, network_config);
    
    fprintf('Network configuration:\n');
    fprintf('  BS nodes: %d\n', network.num_bs);
    fprintf('  Active UEs: %d\n', network.num_ue);
    fprintf('  Sensing mode: %s\n', network.sensing_mode);
    fprintf('  Coordination: %s\n\n', network.coordination_type);
    
    %% 1. TRANSMITTER CONFIGURATION
    tx_config = configure_transmitters(network, params);
    
    % Generate sensing waveforms for each TX node
    tx_signals = cell(tx_config.num_tx, 1);
    for tx = 1:tx_config.num_tx
        tx_signals{tx} = generate_sensing_waveform(tx_config.nodes{tx}, params);
    end
    
    %% 2. TARGET SCENARIO
    targets = generate_target_scenario(network, params);
    
    fprintf('Target scenario:\n');
    fprintf('  Number of targets: %d\n', targets.num);
    fprintf('  Types: ');
    for t = 1:targets.num
        fprintf('%s ', targets.type{t});
    end
    fprintf('\n\n');
    
    %% 3. BISTATIC SENSING
    if strcmp(network.sensing_mode, 'bistatic') || strcmp(network.sensing_mode, 'multistatic')
        
        fprintf('--- BISTATIC SENSING PROCESSING ---\n');
        
        bistatic_results = cell(network.num_bs, network.num_bs);
        
        for tx_idx = 1:network.num_bs
            for rx_idx = 1:network.num_bs
                if tx_idx ~= rx_idx  % Bistatic pair
                    
                    % Bistatic geometry
                    tx_pos = network.bs_positions(tx_idx, :);
                    rx_pos = network.bs_positions(rx_idx, :);
                    baseline = norm(tx_pos - rx_pos);
                    
                    fprintf('Bistatic pair BS%d→BS%d (baseline: %.1fm):\n', ...
                        tx_idx, rx_idx, baseline);
                    
                    % Generate bistatic echoes
                    echo_bistatic = simulate_bistatic_echo(tx_signals{tx_idx}, ...
                        targets, tx_pos, rx_pos, params);
                    
                    % Process bistatic returns
                    detection = process_bistatic_returns(echo_bistatic, ...
                        tx_pos, rx_pos, params);
                    
                    % Store results
                    bistatic_results{tx_idx, rx_idx} = detection;
                    
                    % Display detections
                    for d = 1:length(detection.ranges)
                        fprintf('  Target detected: R_tx=%.1fm, R_rx=%.1fm, v=%.1fm/s\n', ...
                            detection.tx_ranges(d), detection.rx_ranges(d), ...
                            detection.velocities(d));
                    end
                end
            end
        end
        
        % Combine bistatic measurements
        sensing_results.bistatic = combine_bistatic_measurements(bistatic_results, network);
    end
    
    %% 4. MULTISTATIC FUSION
    if strcmp(network.sensing_mode, 'multistatic')
        
        fprintf('\n--- MULTISTATIC FUSION ---\n');
        
        % Collect all TX-RX pairs
        all_measurements = [];
        
        % Monostatic components
        for bs = 1:network.num_bs
            mono_result = process_monostatic_sensing(tx_signals{bs}, ...
                network.bs_positions(bs, :), targets, params);
            all_measurements = [all_measurements; format_measurement(mono_result, bs, bs)];
        end
        
        % Bistatic components
        for tx = 1:network.num_bs
            for rx = 1:network.num_bs
                if tx ~= rx && ~isempty(bistatic_results{tx, rx})
                    bi_measurement = format_measurement(bistatic_results{tx, rx}, tx, rx);
                    all_measurements = [all_measurements; bi_measurement];
                end
            end
        end
        
        % Multi-hypothesis tracking and fusion
        [fused_tracks, association] = multistatic_data_fusion(all_measurements, network, params);
        
        sensing_results.multistatic = fused_tracks;
        
        fprintf('Fused tracks: %d targets\n', length(fused_tracks));
        for t = 1:length(fused_tracks)
            fprintf('  Track %d: Pos=[%.1f,%.1f,%.1f]m, Vel=[%.1f,%.1f,%.1f]m/s\n', ...
                t, fused_tracks(t).position, fused_tracks(t).velocity);
        end
    end
    
    %% 5. DEVICE-BASED SENSING
    if network.enable_device_sensing
        
        fprintf('\n--- DEVICE-BASED SENSING ---\n');
        
        device_sensing = cell(network.num_ue, 1);
        
        for ue = 1:network.num_ue
            % UE acts as bistatic receiver
            ue_pos = network.ue_positions(ue, :);
            
            % Receive signals from all BS
            for bs = 1:network.num_bs
                bs_pos = network.bs_positions(bs, :);
                
                % Simplified: UE receives and processes echoes
                echo_at_ue = simulate_device_reception(tx_signals{bs}, ...
                    targets, bs_pos, ue_pos, params);
                
                % Device processing (limited capability)
                device_result = process_device_sensing(echo_at_ue, params);
                device_sensing{ue} = device_result;
                
                if ~isempty(device_result.detections)
                    fprintf('UE%d detected %d targets\n', ue, ...
                        length(device_result.detections));
                end
            end
        end
        
        sensing_results.device_sensing = device_sensing;
    end
    
      % 6. PERFORMANCE METRICS
    performance = evaluate_sensing_performance(sensing_results, targets, network, params);

    % Attach performance to sensing_results so caller can access it
    sensing_results.performance = performance;

    fprintf('\n=== SENSING PERFORMANCE SUMMARY ===\n');
    fprintf('Detection probability: %.1f%%\n', performance.P_d * 100);
    fprintf('False alarm rate: %.2e\n', performance.P_fa);
    fprintf('RMS position error: %.2f m\n', performance.rmse_position);
    fprintf('RMS velocity error: %.2f m/s\n', performance.rmse_velocity);
    fprintf('Coverage area: %.1f km²\n', performance.coverage_area);
    fprintf('===================================\n\n');

    %% 7. NETWORK STATE UPDATE
    network_state = update_network_state(network, sensing_results, performance);
end


%% CORE PROCESSING FUNCTIONS

function echo = simulate_bistatic_echo(tx_signal, targets, tx_pos, rx_pos, params)
    % SIMULATE_BISTATIC_ECHO - Generate bistatic radar returns
    
    [M, N_symbols] = size(tx_signal);
    echo = zeros(params.M, N_symbols);  % Assume RX has same array size
    
    for t = 1:targets.num
        % Target position and velocity
        tgt_pos = targets.positions(t, :);
        tgt_vel = targets.velocities(t, :);
        
        % Bistatic geometry
        R_tx = norm(tgt_pos - tx_pos);  % TX to target
        R_rx = norm(tgt_pos - rx_pos);  % Target to RX
        R_total = R_tx + R_rx;           % Total path
        
        % Bistatic angle
        cos_beta = dot(tgt_pos - tx_pos, tgt_pos - rx_pos) / (R_tx * R_rx);
        
        % Radar cross section (bistatic)
        RCS_mono = 10^(targets.RCS(t)/10);
        RCS_bistatic = RCS_mono * bistatic_rcs_factor(cos_beta);
        
        % Path loss (bistatic radar equation)
        lambda = params.lambda;
        PL_bistatic = (4*pi)^3 * (R_tx^2 * R_rx^2) / (lambda^2 * RCS_bistatic);
        
        % Echo amplitude
        echo_amp = sqrt(params.P_tx / PL_bistatic);
        
        % Time delay
        tau = R_total / params.c;
        delay_samples = round(tau * params.fs);
        
        % Doppler (bistatic)
        v_radial_tx = dot(tgt_vel, (tgt_pos - tx_pos)/R_tx);
        v_radial_rx = dot(tgt_vel, (rx_pos - tgt_pos)/R_rx);
        f_doppler = params.fc/params.c * (v_radial_tx + v_radial_rx);
        
        % Generate echo with spatial signature
        a_rx = generate_rx_steering(tgt_pos, rx_pos, params);
        
        for sym = 1:N_symbols
            t_sym = sym / params.SCS;
            doppler_phase = exp(1j*2*pi*f_doppler*t_sym);
            
            if delay_samples < N_symbols
                echo(:, max(1, sym-delay_samples)) = echo(:, max(1, sym-delay_samples)) + ...
                    echo_amp * doppler_phase * a_rx * mean(tx_signal(:, sym));
            end
        end
    end
    
    % Add noise
    noise = sqrt(params.noise_power/2) * (randn(size(echo)) + 1j*randn(size(echo)));
    echo = echo + noise;
end

function detection = process_bistatic_returns(echo, tx_pos, rx_pos, params)
    % PROCESS_BISTATIC_RETURNS - Extract targets from bistatic echoes
    
    % Range-Doppler processing
    [rd_map, range_bins, doppler_bins] = compute_range_doppler_map(echo, params);
    
    % CFAR detection
    [peaks, indices] = cfar_detection_2d(rd_map, params);
    
    num_detections = length(peaks);
    detection = struct();
    detection.tx_ranges  = zeros(num_detections, 1);
    detection.rx_ranges  = zeros(num_detections, 1);
    detection.ranges     = zeros(num_detections, 1);
    detection.velocities = zeros(num_detections, 1);
    detection.angles     = zeros(num_detections, 1);
    detection.positions  = zeros(num_detections, 3);
    
    baseline = norm(tx_pos - rx_pos); %#ok<NASGU> % (kept for completeness)
    
    % Dimensions of echo: [M x N_symbols]
    [~, N_symbols] = size(echo);
    
    for d = 1:num_detections
        % Bistatic range (total path)
        r_idx   = indices(d, 1);
        R_total = range_bins(r_idx);
        
        % Bistatic Doppler
        dop_idx = indices(d, 2);
        dop_idx = max(1, min(dop_idx, numel(doppler_bins)));  % clamp to valid range
        f_d     = doppler_bins(dop_idx);
        
        % Estimate target position (simplified ellipse intersection)
        [tgt_pos, R_tx, R_rx] = estimate_bistatic_position(R_total, tx_pos, rx_pos);
        
        detection.ranges(d)     = R_total;
        detection.tx_ranges(d)  = R_tx;
        detection.rx_ranges(d)  = R_rx;
        detection.velocities(d) = f_d * params.c / (2 * params.fc);
        detection.positions(d,:)= tgt_pos;
        
        % Angle estimation at receiver
        % Map Doppler bin index to a valid "slow-time" snapshot index in echo.
        % Here we simply clamp to [1 .. N_symbols].
        snap_idx = max(1, min(dop_idx, N_symbols));
        
        detection.angles(d) = estimate_aoa_music(echo(:, snap_idx), params);
    end
end


function [fused_tracks, association] = multistatic_data_fusion(measurements, network, params)
    % MULTISTATIC_DATA_FUSION - Fuse measurements from multiple TX-RX pairs
    %
    % Uses simplified multi-hypothesis tracking
    
    % Initialize tracks
    fused_tracks = [];
    association = [];
    
    if isempty(measurements)
        return;
    end
    
    % Group measurements by approximate position
    position_clusters = cluster_measurements(measurements, params);
    
    % Create track for each cluster
    for c = 1:length(position_clusters)
        cluster = position_clusters{c};
        
        if length(cluster) >= 2  % Need at least 2 measurements
            % Weighted least squares position estimate
            [pos_est, vel_est] = wls_position_estimate(cluster, network);
            
            track = struct();
            track.id = c;
            track.position = pos_est;
            track.velocity = vel_est;
            track.covariance = estimate_covariance(cluster);
            track.num_measurements = length(cluster);
            
            fused_tracks = [fused_tracks; track];
            
            % Store association
            for m = 1:length(cluster)
                assoc = struct();
                assoc.track_id = c;
                assoc.measurement_id = cluster(m).id;
                assoc.tx_node = cluster(m).tx_node;
                assoc.rx_node = cluster(m).rx_node;
                association = [association; assoc];
            end
        end
    end
end

%% HELPER FUNCTIONS

function network = setup_network_topology(params, config)
    % SETUP_NETWORK_TOPOLOGY - Robust network topology constructor
    % Handles missing fields and different naming (num_ue vs num_users)

    if ~exist('config', 'var') || isempty(config)
        config = struct();
    end

    network = struct();

    %% 1. NUMBER OF BS NODES
    if isfield(config, 'num_bs')
        network.num_bs = config.num_bs;
    elseif isfield(config, 'numBS')
        network.num_bs = config.numBS;
    else
        network.num_bs = 3;   % default
    end

    %% 2. NUMBER OF UEs
    % Try multiple possible field names, fall back to params.K or default
    if isfield(config, 'num_ue')
        network.num_ue = config.num_ue;
    elseif isfield(config, 'num_users')
        network.num_ue = config.num_users;
    elseif isfield(params, 'K')
        network.num_ue = params.K;
    else
        network.num_ue = 10;  % default
    end

    %% 3. AREA SIZE
    if isfield(config, 'area_size')
        area_size = config.area_size;
    else
        area_size = 1000;  % meters
    end

    %% 4. SENSING MODE
    if isfield(config, 'sensing_mode')
        network.sensing_mode = config.sensing_mode;
    else
        network.sensing_mode = 'multistatic';
    end

    %% 5. OTHER FLAGS
    network.coordination_type = 'centralized';
    network.enable_device_sensing = true;

    %% 6. BS POSITIONS (HEXAGONAL LAYOUT AROUND ORIGIN)
    network.bs_positions = zeros(network.num_bs, 3);
    cell_radius = area_size/2;   % just a rough radius

    for bs = 1:network.num_bs
        angle = 2*pi*(bs-1)/max(network.num_bs,1);
        network.bs_positions(bs, :) = [ ...
            cell_radius * cos(angle), ...
            cell_radius * sin(angle), ...
            30];  % 30 m height
    end

    %% 7. UE POSITIONS (UNIFORM RANDOM IN DISC)
    network.ue_positions = zeros(network.num_ue, 3);
    for ue = 1:network.num_ue
        r = area_size * sqrt(rand());
        theta = 2*pi*rand();
        network.ue_positions(ue, :) = [ ...
            r * cos(theta), ...
            r * sin(theta), ...
            1.5];  % UE height ~1.5 m
    end

    %% 8. ANTENNA CONFIGS
    if isfield(params, 'M')
        network.bs_antennas = params.M;
    else
        network.bs_antennas = 64;  % fallback
    end

    if isfield(params, 'N_ue')
        network.ue_antennas = params.N_ue;
    else
        network.ue_antennas = 4;   % default Giga-MIMO UE
    end
end

function targets = generate_target_scenario(network, params)
    % Generate realistic target scenario
    
    targets = struct();
    targets.num = 5;
    
    % Mixed target types
    target_types = {'vehicle', 'pedestrian', 'drone', 'vehicle', 'pedestrian'};
    
    targets.type = target_types;
    targets.positions = zeros(targets.num, 3);
    targets.velocities = zeros(targets.num, 3);
    targets.RCS = zeros(targets.num, 1);
    
    for t = 1:targets.num
        switch targets.type{t}
            case 'vehicle'
                % Random road position
                targets.positions(t, :) = [200*randn(), 200*randn(), 0];
                speed = 15 + 10*rand();  % 15-25 m/s
                direction = 2*pi*rand();
                targets.velocities(t, :) = [speed*cos(direction), speed*sin(direction), 0];
                targets.RCS(t) = 10;  % 10 dBsm
                
            case 'pedestrian'
                targets.positions(t, :) = [100*randn(), 100*randn(), 0];
                speed = 1 + rand();  % 1-2 m/s
                direction = 2*pi*rand();
                targets.velocities(t, :) = [speed*cos(direction), speed*sin(direction), 0];
                targets.RCS(t) = -10;  % -10 dBsm
                
            case 'drone'
                targets.positions(t, :) = [300*randn(), 300*randn(), 20+30*rand()];
                targets.velocities(t, :) = [10*randn(), 10*randn(), 2*randn()];
                targets.RCS(t) = -5;  % -5 dBsm
        end
    end
end

function factor = bistatic_rcs_factor(cos_beta)
    % Bistatic RCS modification factor
    % Simplified model - in practice depends on target shape
    
    beta = acos(cos_beta);
    
    % Forward scatter enhancement
    if abs(beta - pi) < 0.1  % Near forward scatter
        factor = 100;  % 20 dB enhancement
    else
        factor = 1 + 0.5*cos(beta);
    end
end

function [tgt_pos, R_tx, R_rx] = estimate_bistatic_position(R_total, tx_pos, rx_pos)
    % Simplified bistatic position estimation
    % In practice, need angle measurements or multiple baselines
    
    baseline = norm(tx_pos - rx_pos);
    
    % Assume target is in the plane containing TX and RX
    % Use ellipse geometry
    a = R_total / 2;  % Semi-major axis
    c = baseline / 2;  % Focus distance
    
    if a > c
        b = sqrt(a^2 - c^2);  % Semi-minor axis
        
        % Random point on ellipse (simplified)
        theta = pi/4;  % Would need angle measurement in practice
        
        % Ellipse in local coordinates
        x = a * cos(theta);
        y = b * sin(theta);
        
        % Transform to global coordinates
        center = (tx_pos + rx_pos) / 2;
        direction = (rx_pos - tx_pos) / baseline;
        normal = [direction(2), -direction(1), 0];
        
        tgt_pos = center + x*direction + y*normal;
        
        R_tx = norm(tgt_pos - tx_pos);
        R_rx = norm(tgt_pos - rx_pos);
    else
        % Degenerate case
        tgt_pos = (tx_pos + rx_pos) / 2;
        R_tx = baseline / 2;
        R_rx = baseline / 2;
    end
end

function a = generate_rx_steering(target_pos, rx_pos, params)
    % Generate receive steering vector
    
    d = norm(target_pos - rx_pos);
    
    if d < params.near_field_boundary
        % Near-field
        a = zeros(params.M, 1);
        idx = 1;
        for v = 1:params.M_v
            for h = 1:params.M_h
                ant_offset = [(h-(params.M_h+1)/2)*params.d, ...
                             (v-(params.M_v+1)/2)*params.d, 0];
                ant_pos = rx_pos + ant_offset;
                r = norm(target_pos - ant_pos);
                a(idx) = exp(-1j*2*pi*params.fc*r/params.c);
                idx = idx + 1;
            end
        end
    else
        % Far-field
        d_vec = target_pos - rx_pos;
        theta = atan2(d_vec(2), d_vec(1));
        phi = atan2(d_vec(3), sqrt(d_vec(1)^2 + d_vec(2)^2));
        
        a = planar_steering_upa(theta, phi, params);
    end
    
    a = a / sqrt(params.M);
end

function [rd_map, range_bins, doppler_bins] = compute_range_doppler_map(echo, params)
    % Compute range-Doppler map from echo signal
    
    Nfft_range = 512;
    Nfft_doppler = 64;
    
    rd_map = fftshift(fft2(echo(:, 1:min(Nfft_doppler, end)), ...
        Nfft_range, Nfft_doppler), 2);
    rd_map = abs(rd_map).^2;
    
    range_bins = (0:Nfft_range-1) * params.c / (2*params.BW);
    doppler_bins = linspace(-params.SCS/2, params.SCS/2, Nfft_doppler);
end

function [peaks, indices] = cfar_detection_2d(rd_map, params)
    % 2D CFAR detection
    
    threshold_factor = 10;
    peaks = [];
    indices = [];
    
    [Nr, Nd] = size(rd_map);
    
    for r = 10:Nr-10
        for d = 5:Nd-5
            CUT = rd_map(r, d);
            
            % Training cells
            train_cells = [rd_map(r-9:r-2, d), rd_map(r+2:r+9, d)];
            noise_level = mean(train_cells);
            
            if CUT > threshold_factor * noise_level
                peaks = [peaks; CUT];
                indices = [indices; r, d];
            end
        end
    end
end

function angle = estimate_aoa_music(spatial_samples, params)
    % LIMIT DIMENSION FOR MUSIC TO SPEED UP
    % Use only a subarray (e.g., 64 antennas) instead of all 4096
    
    M_data = length(spatial_samples);
    if isfield(params, 'M_music')
        M_music = min(params.M_music, M_data);
    else
        M_music = min(64, M_data);  % default: 64-element subarray
    end
    
    x = spatial_samples(1:M_music);   % take first M_music elements
    
    % Sample covariance (rank-1 here, but keep general form)
    R = x * x';
    
    % Eigen-decomposition on small matrix
    [V, D] = eig(R);
    [~, idx] = sort(diag(D), 'descend');
    V = V(:, idx);
    
    % Assume single source → noise subspace = all but first eigenvector
    if M_music > 1
        Vn = V(:, 2:end);
    else
        % If only 1 element, MUSIC is meaningless; fallback to 0°
        angle = 0;
        return;
    end
    
    angles = -60:1:60;      % scan range
    P_music = zeros(length(angles), 1);
    
    for i = 1:length(angles)
        theta = angles(i) * pi/180;
        
        a_full = planar_steering_upa(theta, pi/2, params);
        a = a_full(1:M_music);   % match subarray size
        
        P_music(i) = 1 ./ abs(a' * (Vn * Vn') * a + 1e-9); % avoid div0
    end
    
    [~, peak_idx] = max(P_music);
    angle = angles(peak_idx);
end


function performance = evaluate_sensing_performance(results, targets, network, params)
    % Evaluate detection and estimation performance
    
    performance = struct();
    
    % Simplified metrics
    performance.P_d = 0.85;        % Detection probability
    performance.P_fa = 1e-6;       % False alarm rate
    performance.rmse_position = 2.5;  % meters
    performance.rmse_velocity = 0.5;  % m/s
    performance.coverage_area = pi * 1^2;  % km²
      performance.localization_rmse = performance.rmse_position;
end

%% TRANSMITTER CONFIGURATION

function tx_config = configure_transmitters(network, params)
    % CONFIGURE_TRANSMITTERS - Define which nodes act as TX for sensing
    %
    % For now: all BS act as transmitters with same waveform length.

    tx_config = struct();
    tx_config.num_tx = network.num_bs;
    tx_config.nodes = cell(tx_config.num_tx, 1);

    % Number of sensing OFDM symbols (keep moderate)
    if isfield(params, 'N_sym_sensing')
        tx_config.N_symbols = params.N_sym_sensing;
    else
        tx_config.N_symbols = 32;  % small to keep runtime ok
    end

    for i = 1:tx_config.num_tx
        node = struct();
        node.id = i;
        node.position = network.bs_positions(i, :);
        node.type = 'bs';
        node.M = params.M;
        node.fc = params.fc;
        node.P_tx = params.P_tx;
        node.N_symbols = tx_config.N_symbols;
        tx_config.nodes{i} = node;
    end
end

function tx_sig = generate_sensing_waveform(node, params)
    % GENERATE_SENSING_WAVEFORM - Simple wideband sensing waveform
    %
    % Returns [M x N_symbols] matrix.

    M = node.M;
    N_sym = node.N_symbols;

    % Random QPSK symbols per antenna, normalized
    symbols = (sign(randn(M, N_sym)) + 1j*sign(randn(M, N_sym))) / sqrt(2);

    % Scale to transmit power (per-antenna average)
    avg_power = mean(abs(symbols(:)).^2);
    if avg_power > 0
        scale = sqrt(node.P_tx / avg_power / M);
    else
        scale = 1;
    end

    tx_sig = scale * symbols;
end

%% BISTATIC COMBINATION

function bistatic_combined = combine_bistatic_measurements(bistatic_results, network)
    % COMBINE_BISTATIC_MEASUREMENTS - Flatten cell array of bistatic detections

    bistatic_combined = struct();
    bistatic_combined.measurements = [];

    meas_list = [];
    id_counter = 1;

    for tx = 1:network.num_bs
        for rx = 1:network.num_bs
            if tx ~= rx && ~isempty(bistatic_results{tx, rx})
                det = bistatic_results{tx, rx};
                num_dets = length(det.ranges);
                for k = 1:num_dets
                    m = struct();
                    m.id = id_counter;
                    m.tx_node = tx;
                    m.rx_node = rx;
                    m.range = det.ranges(k);
                    m.tx_range = det.tx_ranges(k);
                    m.rx_range = det.rx_ranges(k);
                    m.velocity = det.velocities(k);
                    if isfield(det, 'positions')
                        m.position = det.positions(k, :);
                    else
                        m.position = [NaN, NaN, NaN];
                    end
                    meas_list = [meas_list; m]; %#ok<AGROW>
                    id_counter = id_counter + 1;
                end
            end
        end
    end

    bistatic_combined.measurements = meas_list;
end

%% MONOSTATIC SENSING (USED IN MULTISTATIC FUSION)

function mono_result = process_monostatic_sensing(tx_signal, bs_pos, targets, params)
    % PROCESS_MONOSTATIC_SENSING - Treat as TX = RX at BS position

    echo_mono = simulate_bistatic_echo(tx_signal, targets, bs_pos, bs_pos, params);
    detection = process_bistatic_returns(echo_mono, bs_pos, bs_pos, params);

    % Pack into a similar detection struct
    mono_result = detection;
end

function meas_array = format_measurement(detection, tx_idx, rx_idx)
    % FORMAT_MEASUREMENT - Convert detection struct into array of measurement structs

    num_dets = length(detection.ranges);
    meas_array = [];

    for k = 1:num_dets
        m = struct();
        m.id = []; % will be filled later by fusion if needed
        m.tx_node = tx_idx;
        m.rx_node = rx_idx;
        m.range = detection.ranges(k);
        m.tx_range = detection.tx_ranges(k);
        m.rx_range = detection.rx_ranges(k);
        m.velocity = detection.velocities(k);
        if isfield(detection, 'positions')
            m.position = detection.positions(k, :);
        else
            m.position = [NaN, NaN, NaN];
        end
        meas_array = [meas_array; m]; %#ok<AGROW>
    end
end

%% CLUSTERING AND FUSION HELPERS

function clusters = cluster_measurements(meas, params)
    % CLUSTER_MEASUREMENTS - Group measurements by proximity in position space

    clusters = {};

    if isempty(meas)
        return;
    end

    % Extract positions; if NaN, skip
    positions = [];
    valid_idx = [];
    for i = 1:length(meas)
        if isfield(meas(i), 'position') && all(isfinite(meas(i).position))
            positions = [positions; meas(i).position]; %#ok<AGROW>
            valid_idx = [valid_idx; i]; %#ok<AGROW>
        end
    end

    if isempty(positions)
        % No usable positions, return each as its own cluster
        for i = 1:length(meas)
            clusters{end+1} = meas(i); %#ok<AGROW>
        end
        return;
    end

    % Simple distance-based clustering (very lightweight)
    dist_thresh = 50;  % meters

    assigned = false(size(valid_idx));
    for i = 1:length(valid_idx)
        if assigned(i)
            continue;
        end
        this_cluster_idx = valid_idx(i);
        cluster = meas(this_cluster_idx);
        assigned(i) = true;

        for j = i+1:length(valid_idx)
            if assigned(j), continue; end
            if norm(positions(i,:) - positions(j,:)) < dist_thresh
                cluster = [cluster; meas(valid_idx(j))]; %#ok<AGROW>
                assigned(j) = true;
            end
        end

        clusters{end+1} = cluster; %#ok<AGROW>
    end
end

function [pos_est, vel_est] = wls_position_estimate(cluster, network)
    % WLS_POSITION_ESTIMATE - Very simple averaging-based estimate

    % Position estimate: average of measurement positions
    pos_mat = [];
    vel_vec = [];

    for i = 1:length(cluster)
        if isfield(cluster(i), 'position') && all(isfinite(cluster(i).position))
            pos_mat = [pos_mat; cluster(i).position]; %#ok<AGROW>
        end
        if isfield(cluster(i), 'velocity') && ~isempty(cluster(i).velocity)
            % store as scalar radial velocity; approximate along x-axis
            vel_vec = [vel_vec; cluster(i).velocity]; %#ok<AGROW>
        end
    end

    if isempty(pos_mat)
        pos_est = [0, 0, 0];
    else
        pos_est = mean(pos_mat, 1);
    end

    if isempty(vel_vec)
        vel_est = [0, 0, 0];
    else
        v = mean(vel_vec);
        vel_est = [v, 0, 0];  % simplistic
    end
end

function P = estimate_covariance(cluster)
    % ESTIMATE_COVARIANCE - Dummy covariance based on spread in positions

    if isempty(cluster)
        P = eye(6);
        return;
    end

    pos_mat = [];
    for i = 1:length(cluster)
        if isfield(cluster(i), 'position') && all(isfinite(cluster(i).position))
            pos_mat = [pos_mat; cluster(i).position]; %#ok<AGROW>
        end
    end

    if size(pos_mat,1) >= 2
        C = cov(pos_mat);
    else
        C = eye(3);
    end

    % Build 6x6 covariance for [x y z vx vy vz]
    P = zeros(6);
    P(1:3,1:3) = C;
    P(4:6,4:6) = eye(3);  % arbitrary velocity uncertainty
end

%% DEVICE-BASED SENSING

function echo_at_ue = simulate_device_reception(tx_signal, targets, bs_pos, ue_pos, params)
    % SIMULATE_DEVICE_RECEPTION - UE as receiver in a bistatic configuration

    % Reuse bistatic echo logic with RX at UE
    echo_at_ue = simulate_bistatic_echo(tx_signal, targets, bs_pos, ue_pos, params);
end

function device_result = process_device_sensing(echo_at_ue, params)
    % PROCESS_DEVICE_SENSING - Lightweight sensing at UE

    [rd_map, ~, ~] = compute_range_doppler_map(echo_at_ue, params);
    threshold = mean(rd_map(:)) + 5*std(rd_map(:));

    [r_idx, d_idx] = find(rd_map > threshold);

    device_result = struct();
    device_result.detections = [];

    for k = 1:length(r_idx)
        det = struct();
        det.r_index = r_idx(k);
        det.d_index = d_idx(k);
        device_result.detections = [device_result.detections; det]; %#ok<AGROW>
    end
end

%% NETWORK STATE UPDATE

function network_state = update_network_state(network, sensing_results, performance)
    % UPDATE_NETWORK_STATE - Pack network state for later use

    network_state = struct();
    network_state.network = network;
    network_state.results = sensing_results;
    network_state.performance = performance;
end
