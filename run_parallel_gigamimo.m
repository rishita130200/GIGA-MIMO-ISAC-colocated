%% PARALLEL_MAIN.m - Uses all CPU cores

function run_parallel_gigamimo()
    % ENABLE PARALLEL POOL
    if isempty(gcp('nocreate'))
        parpool('local', feature('numcores'));  % Use all cores
    end
    
    params = initialize_params();
    
    % === PARALLEL CHANNEL GENERATION ===
    fprintf('Generating channels in parallel...\n');
    tic;
    
    K = params.K;
    M = params.M;
    H_channel = zeros(K, M);
    
    parfor k = 1:K  % PARALLEL USER LOOP
        % Each worker processes one user
        user_pos = generate_user_position(k);
        h_k = generate_user_channel_vectorized(user_pos, params);
        H_channel(k, :) = h_k;
    end
    
    toc;
    
    % === PARALLEL SINR CALCULATION ===
    fprintf('Computing SINR in parallel...\n');
    tic;
    
    sinr_users = zeros(K, 1);
    rate_users = zeros(K, 1);
    
    parfor k = 1:K  % PARALLEL SINR
        h_k = H_channel(k, :);
        w_k = W_hybrid(:, k);
        
        % Signal power
        signal = abs(h_k * w_k)^2;
        
        % Interference (vectorized)
        W_others = W_hybrid(:, [1:k-1, k+1:end]);
        interference = sum(abs(h_k * W_others).^2);
        
        sinr_users(k) = signal / (interference + params.noise_power);
        rate_users(k) = log2(1 + sinr_users(k));
    end
    
    toc;
    
    % === PARALLEL SENSING PROCESSING ===
    fprintf('Processing sensing in parallel...\n');
    tic;
    
    num_range_bins = 512;
    num_doppler_bins = 64;
    range_doppler_map = zeros(num_range_bins, num_doppler_bins);
    
    parfor r = 1:num_range_bins  % PARALLEL RANGE BINS
        % Each worker processes one range bin
        for d = 1:num_doppler_bins
            range_doppler_map(r, d) = process_range_doppler_bin(r, d, echo_signal, params);
        end
    end
    
    toc;
end

% Helper function for parallel processing
function h = generate_user_channel_vectorized(user_pos, params)
    % Generate channel for single user (called in parallel)
    
    % Antenna positions (vectorized)
    [h_idx, v_idx] = meshgrid(1:params.M_h, 1:params.M_v);
    ant_x = (h_idx(:) - (params.M_h+1)/2) * params.d;
    ant_y = (v_idx(:) - (params.M_v+1)/2) * params.d;
    ant_positions = [ant_x, ant_y, zeros(params.M, 1)];
    
    % Distance to user
    distances = sqrt(sum((ant_positions - user_pos).^2, 2));
    
    % Path loss
    d_3D = mean(distances);
    PL = 32.4 + 21*log10(d_3D) + 20*log10(params.fc/1e9);
    
    % Channel (vectorized)
    if d_3D < params.near_field_boundary
        % Spherical wave
        h = exp(-1j*2*pi*params.fc*distances/params.c);
    else
        % Planar wave
        k_vec = 2*pi/params.lambda * (user_pos - mean(ant_positions)) / d_3D;
        phases = ant_positions * k_vec';
        h = exp(1j*phases);
    end
    
    % Add fading and path loss
    h = h.' .* (randn(1, params.M) + 1j*randn(1, params.M))/sqrt(2);
    h = h * 10^(-PL/20) / sqrt(params.M);
end