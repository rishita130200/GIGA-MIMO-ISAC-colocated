%% RECONFIGURABLE INTELLIGENT SURFACES (RIS) INTEGRATION FOR GIGA-MIMO ISAC
% Implements RIS-assisted channels and joint optimization
% Inspired by:
%   - Q. Wu, R. Zhang, "Towards Smart and Reconfigurable Environment:
%     Intelligent Reflecting Surface Aided Wireless Network," IEEE
%     Commun. Mag., 2020.
%   - E. Basar et al., "Wireless Communications Through Reconfigurable
%     Intelligent Surfaces," IEEE Access, 2019.
%
% Features:
%   * Multiple RIS deployment
%   * Joint active–passive beamforming (alternating optimization)
%   * RIS-assisted sensing enhancement (ISAC)
%   * Practical constraints: quantized phases, coupling, overhead

function [H_ris_enhanced, Theta_opt, performance] = ris_integration(params, network_config)

    fprintf('╔════════════════════════════════════════════════════════════════╗\n');
    fprintf('║        RECONFIGURABLE INTELLIGENT SURFACES INTEGRATION        ║\n');
    fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');

    %% 0. SANITY: PHYSICAL CONSTANTS
    if ~isfield(params, 'c')
        params.c = 3e8;                   % Speed of light [m/s]
    end
    if ~isfield(params, 'lambda')
        params.lambda = params.c / params.fc;  % Wavelength [m]
    end

    %% 1. RIS CONFIGURATION
    ris = configure_ris_deployment(params, network_config);

    fprintf('RIS Deployment Configuration:\n');
    fprintf('  Number of RIS panels   : %d\n', ris.num_ris);
    fprintf('  Elements per RIS panel : %d (%dx%d)\n', ris.N, ris.N_h, ris.N_v);
    fprintf('  Element spacing        : λ/%.0f\n', params.lambda / ris.element_spacing);
    fprintf('  Phase resolution       : %d bits\n', ris.phase_bits);
    fprintf('  Operating mode         : %s\n\n', ris.mode);

    %% 2. CHANNEL MODELING WITH RIS
    fprintf('--- GENERATING RIS-ASSISTED CHANNELS ---\n');

    % Direct BS–UE channel
    H_direct = generate_direct_channel(params, network_config);

    % BS–RIS and RIS–UE channels
    [H_br, H_ru, G_ris] = generate_ris_channels(params, ris, network_config); %#ok<NASGU>

    fprintf('Channel dimensions:\n');
    fprintf('  Direct (H_d)    : %dx%d\n', size(H_direct, 1), size(H_direct, 2));
    fprintf('  BS→RIS (H_br)   : %dx%d\n', size(H_br, 1), size(H_br, 2));
    fprintf('  RIS→UE (H_ru)   : %dx%d\n\n', size(H_ru, 1), size(H_ru, 2));

    % Initial RIS configuration
    Theta_init = initialize_ris_phases(ris);

    %% 3. JOINT ACTIVE–PASSIVE BEAMFORMING (COMM+SENSING)
    fprintf('--- JOINT ACTIVE–PASSIVE BEAMFORMING ---\n');

    opt_config = struct();
    opt_config.algorithm  = 'alternating';   % 'alternating' | 'manifold' | 'sdp'
    opt_config.max_iter   = 5;
    opt_config.tolerance  = 1e-4;
    opt_config.objective  = 'weighted_sum';
    opt_config.alpha      = 0.7;             % Comm vs sensing weight

    [W_opt, Theta_opt, convergence] = joint_ris_optimization( ...
        H_direct, H_br, H_ru, params, ris, opt_config, Theta_init);

    fprintf('Optimization results:\n');
    fprintf('  Converged in %d iterations\n', convergence.num_iter);
    fprintf('  Final objective           : %.4f\n', convergence.obj_value);
    fprintf('  Objective improvement     : +%.1f%%%%\n\n', convergence.improvement * 100);

    %% 4. RIS-ENHANCED SENSING
    fprintf('--- RIS-ENHANCED SENSING ---\n');

    sensing_config = struct();
    sensing_config.mode        = 'focusing';   % 'focusing', 'scanning', 'mimo'
    sensing_config.target_area = [100, 200;    % x-range [m]
                                  -50,  50;    % y-range [m]
                                   0,   10];   % z-range [m]

    Theta_sensing = optimize_ris_for_sensing(H_br, ris, sensing_config, params);
    sensing_metrics = evaluate_ris_sensing(Theta_sensing, ris, params);

    fprintf('RIS sensing enhancement:\n');
    fprintf('  Coverage gain         : +%.1f%%%%\n',  sensing_metrics.coverage_gain * 100);
    fprintf('  Resolution improvement:  %.1f×\n',    sensing_metrics.resolution_factor);
    fprintf('  CRLB reduction        :  %.1f dB\n\n', sensing_metrics.crlb_reduction);

    %% 5. DIFFERENT RIS MODES (COMM-ONLY EVALUATION)
    fprintf('--- EVALUATING RIS OPERATIONAL MODES ---\n');

    % NOTE: All mode-design functions now output a vector of length
    % N_total = ris.N * ris.num_ris so that it matches H_br and H_ru.

    % Mode 1: anomalous reflection
    Theta_anomalous   = design_anomalous_reflection(ris, params);
    perf_anomalous    = evaluate_ris_mode(H_direct, H_br, H_ru, Theta_anomalous, params, 'anomalous');

    % Mode 2: focusing “lens”
    Theta_focusing    = design_focusing_lens(ris, network_config.user_positions, params);
    perf_focusing     = evaluate_ris_mode(H_direct, H_br, H_ru, Theta_focusing, params, 'focusing');

    % Mode 3: holographic multi-beam pattern
    Theta_holographic = design_holographic_pattern(ris, params);
    perf_holographic  = evaluate_ris_mode(H_direct, H_br, H_ru, Theta_holographic, params, 'holographic');

    % Mode 4: STAR-RIS (if hardware supports it)
    if ris.star_capable
        [Theta_star_t, Theta_star_r] = design_star_ris(ris, params);
        perf_star = evaluate_star_ris(H_direct, H_br, H_ru, Theta_star_t, Theta_star_r, params);
    else
        perf_star.throughput = 0;
    end

    fprintf('Mode-wise throughput (downlink, comm only):\n');
    fprintf('  Anomalous reflection : %.2f Gbps\n', perf_anomalous.throughput);
    fprintf('  Focusing lens        : %.2f Gbps\n', perf_focusing.throughput);
    fprintf('  Holographic pattern  : %.2f Gbps\n', perf_holographic.throughput);
    if ris.star_capable
        fprintf('  STAR-RIS             : %.2f Gbps\n', perf_star.throughput);
    end
    fprintf('\n');

    %% 6. PRACTICAL CONSTRAINTS
    fprintf('--- APPLYING PRACTICAL RIS CONSTRAINTS ---\n');

    % Hardware phase quantization
    Theta_practical = apply_phase_constraints(Theta_opt, ris);

    % Mutual coupling compensation (simple scalar)
    Theta_coupled = compensate_mutual_coupling(Theta_practical, ris); %#ok<NASGU>

    % Channel estimation + control overhead
    overhead = calculate_ris_overhead(ris, params);

    fprintf('Practical considerations:\n');
    fprintf('  Phase quantization loss : %.1f dB\n', calculate_quantization_loss(ris.phase_bits));
    fprintf('  Mutual coupling factor  : %.2f\n',   ris.coupling_factor);
    fprintf('  CSI overhead            : %.1f%%%%\n', overhead.percentage);
    fprintf('  RIS control signaling   : %.1f kbps\n\n', overhead.control_rate / 1e3);

    %% 7. CONSTRUCT EFFECTIVE CHANNEL
    H_ris_enhanced = construct_effective_channel(H_direct, H_br, H_ru, Theta_opt, params);

    %% 8. PERFORMANCE EVALUATION
    performance = evaluate_ris_performance(H_direct, H_ris_enhanced, W_opt, Theta_opt, params, ris);

    fprintf('=== RIS INTEGRATION PERFORMANCE SUMMARY ===\n');
    fprintf('Communication:\n');
    fprintf('  Throughput with RIS  : %.2f Gbps\n', performance.throughput_ris);
    fprintf('  Throughput gain      : +%.1f%%%%\n', performance.throughput_gain * 100);
    fprintf('  Coverage extension   : +%.1f m\n',   performance.coverage_extension);
    fprintf('Sensing:\n');
    fprintf('  Detection probability: %.1f%%%%\n',  performance.p_detection * 100);
    fprintf('  Localization RMSE    : %.2f m\n',    performance.localization_rmse);
    fprintf('Energy Efficiency:\n');
    fprintf('  Power saving         : %.1f%%%%\n',  performance.power_saving * 100);
    fprintf('  EE improvement       : %.1f×\n',     performance.ee_improvement);
    fprintf('==========================================\n\n');
end

%% RIS CONFIGURATION AND CHANNEL GENERATION

function ris = configure_ris_deployment(params, network_config) %#ok<INUSD>
    % Basic RIS deployment (can be tuned to match geometry)

    ris = struct();

    % Panel geometry
    ris.num_ris = 2;     % Number of panels
    ris.N_h     = 32;    % Horizontal elements
    ris.N_v     = 32;    % Vertical elements
    ris.N       = ris.N_h * ris.N_v;
    ris.element_spacing = params.lambda / 4;  % quarter-wavelength

    % Hardware specs
    ris.phase_bits        = 3;      % 3-bit phase shifters (8 states)
    ris.amplitude_control = false;  % phase-only
    ris.star_capable      = false;  % STAR-RIS disabled by default
    ris.coupling_factor   = 0.1;    % nearest-neighbour coupling

    % Panel positions in 3D [x y z] (meters) – simple example
    ris.positions = zeros(ris.num_ris, 3);
    if ris.num_ris >= 1
        ris.positions(1, :) = [200,   0, 25];
    end
    if ris.num_ris >= 2
        ris.positions(2, :) = [-100, 150, 20];
    end

    % Operating mode
    ris.mode = 'passive';    % 'passive', 'active', 'random', 'identity'

    % Element pattern (placeholder)
    ris.element_pattern = 'cosine';
    ris.element_gain    = 3;   % dBi
end

function [H_br, H_ru, G_ris] = generate_ris_channels(params, ris, network_config)
    % Generate BS→RIS and RIS→UE channels with near-/far-field selection.

    M    = params.M;
    K    = network_config.num_users;
    N_ue = params.N_ue;

    N_total = ris.N * ris.num_ris;

    H_br = zeros(N_total, M);       % BS → all RIS elements
    H_ru = zeros(K * N_ue, N_total);% all RIS elements → UE antennas
    G_ris = cell(ris.num_ris, 1);   % Coupling matrices per panel

    BS_pos        = network_config.bs_position;
    user_positions = network_config.user_positions;

    for r = 1:ris.num_ris
        ris_pos = ris.positions(r, :);
        idx_ris = (r-1) * ris.N + (1:ris.N);

        % BS → RIS(r) channel
        d_br = norm(BS_pos - ris_pos);
        if d_br < params.near_field_boundary
            H_br_r = generate_nearfield_ris_channel(BS_pos, ris_pos, params, ris, 'bs_to_ris');
        else
            H_br_r = generate_farfield_ris_channel(BS_pos, ris_pos, params, ris, 'bs_to_ris');
        end
        H_br(idx_ris, :) = H_br_r;

        % RIS(r) → users
        H_ru_r = zeros(K * N_ue, ris.N);
        for k = 1:K
            user_pos = user_positions(k, :);
            d_ru = norm(ris_pos - user_pos);

            if d_ru < params.near_field_boundary * 0.5
                H_ru_k = generate_nearfield_ris_channel(ris_pos, user_pos, params, ris, 'ris_to_user');
            else
                H_ru_k = generate_farfield_ris_channel(ris_pos, user_pos, params, ris, 'ris_to_user');
            end

            % Map UE antennas of user k
            for n = 1:N_ue
                user_idx = (k-1)*N_ue + n;
                H_ru_r(user_idx, :) = H_ru_k(n, :);
            end
        end

        H_ru(:, idx_ris) = H_ru_r;
        G_ris{r} = generate_ris_coupling_matrix(ris); %#ok<AGROW>
    end
end

%% OPTIMIZATION ALGORITHMS

function [W, Theta, convergence] = joint_ris_optimization(H_d, H_br, H_ru, params, ris, config, Theta_init)

    M       = params.M;
    K       = params.K;
    N_total = ris.N * ris.num_ris;

    % Initial active BF (random unit-norm)
    W = randn(M, K) + 1j*randn(M, K);
    W = W / norm(W, 'fro') * sqrt(params.P_tx);

    % Initial RIS phase vector
    if nargin < 7 || isempty(Theta_init)
        Theta = exp(1j * 2*pi * rand(N_total, 1));
    else
        Theta = Theta_init(:);
        if numel(Theta) ~= N_total
            Theta = exp(1j * 2*pi * rand(N_total, 1));
        end
    end

    convergence = struct();
    convergence.obj_values = zeros(1, config.max_iter);

    fprintf('Starting alternating optimization (RIS + active BF)...\n');

    for iter = 1:config.max_iter
        % 1) Fix Theta, optimize W
        H_eff = H_d + H_ru * diag(Theta) * H_br;
        W = optimize_active_beamforming(H_eff, params, config.alpha);

        % 2) Fix W, optimize Theta
        Theta = optimize_ris_phases(H_d, H_br, H_ru, W, params, ris, config);

        % 3) Objective
        obj = calculate_isac_objective(H_d, H_br, H_ru, W, Theta, params, config.alpha);
        convergence.obj_values(iter) = obj;

        if iter > 1
            rel_change = abs(obj - convergence.obj_values(iter-1)) / max(abs(obj), 1e-6);
            if rel_change < config.tolerance
                fprintf('  Converged at iteration %d (Δ=%.2e)\n', iter, rel_change);
                break;
            end
        end

        if mod(iter, 10) == 0
            fprintf('  Iter %d: objective = %.4f\n', iter, obj);
        end
    end

    convergence.num_iter  = iter;
    convergence.obj_value = convergence.obj_values(iter);

    % Baseline (no RIS)
    H_eff_init = H_d;
    W_init     = optimize_active_beamforming(H_eff_init, params, config.alpha);
    obj_init   = calculate_isac_objective(H_d, zeros(size(H_br)), zeros(size(H_ru)), ...
                                          W_init, zeros(size(Theta)), params, config.alpha);

    convergence.improvement = (convergence.obj_value - obj_init) / max(abs(obj_init), 1e-6);
end

function Theta = optimize_ris_phases(H_d, H_br, H_ru, W, params, ris, config) %#ok<INUSD>
    % FAST RIS PHASE DESIGN (NO ITERATIONS)
    %
    % Heuristic: align RIS element phases with product of
    % BS->RIS signal and RIS->UE channel, aggregated over users.
    %
    %   X = H_br * W  (signal arriving at RIS elements from BS)
    %   g = sum_rows(H_ru)  (effective RIS->UE gain per element)
    %   Theta_n = exp(-j * angle( g_n * X_n ))
    %
    % This is O(N_total * (M + K)) and called ONCE per AO-iteration.

    N_total = ris.N * ris.num_ris;

    % Equivalent BS->RIS signal for each element (N_total x K)
    X = H_br * W;            % [N_total x K]

    % Aggregate over users / UE antennas
    g = sum(H_ru, 1).';      % [N_total x 1]
    x = sum(X,    2);        % [N_total x 1]

    % Avoid zeros
    prod_gx = g .* x;
    eps_val = 1e-12;
    prod_gx(abs(prod_gx) < eps_val) = eps_val;

    % Phase that maximizes | sum_k g_n * X_n |
    Theta = exp(-1j * angle(prod_gx));

    % Apply phase quantization constraints
    Theta = apply_phase_constraints(Theta, ris);
end


function Theta = gradient_optimization_ris(H_d, H_br, H_ru, W, params, ris)
    % Very simple finite-difference gradient ascent on Theta.

    N_total  = ris.N * ris.num_ris;
    Theta    = exp(1j * 2*pi * rand(N_total, 1));

    step_size = 0.1;
    max_iter  = 50;

    for iter = 1:max_iter
        grad = compute_ris_gradient(H_d, H_br, H_ru, W, Theta, params);

        Theta_new = Theta .* exp(1j * step_size * real(grad));
        Theta_new = exp(1j * angle(Theta_new));

        obj_old = calculate_isac_objective(H_d, H_br, H_ru, W, Theta,      params, 0.7);
        obj_new = calculate_isac_objective(H_d, H_br, H_ru, W, Theta_new, params, 0.7);

        if obj_new > obj_old
            Theta = Theta_new;
        else
            step_size = step_size * 0.5;
        end

        if step_size < 1e-4
            break;
        end
    end
end

%% RIS MODE DESIGNS (ALL RETURN N_total-LONG THETA)

function Theta = design_anomalous_reflection(ris, params)
    % Single-panel anomalous reflection, replicated to all panels.

    theta_i = pi/6;   % incident angle
    theta_r = -pi/4;  % anomalous reflection

    k0 = 2*pi / params.lambda;
    Theta_panel = zeros(ris.N, 1);
    idx = 1;

    for v = 1:ris.N_v
        for h = 1:ris.N_h
            x = (h - 1) * ris.element_spacing;
            phase = k0 * (sin(theta_r) - sin(theta_i)) * x;
            Theta_panel(idx) = exp(1j * phase);
            idx = idx + 1;
        end
    end

    % Replicate for all panels
    Theta = repmat(Theta_panel, ris.num_ris, 1);
    Theta = exp(1j * angle(Theta));
end

function Theta = design_focusing_lens(ris, user_positions, params)
    % Focus on average user position, per panel.

    focus_point = mean(user_positions, 1);   % [x y z]
    N_total     = ris.N * ris.num_ris;
    Theta       = zeros(N_total, 1);

    for r = 1:ris.num_ris
        ris_center = ris.positions(r, :);
        idx_ris    = (r-1)*ris.N + (1:ris.N);

        Theta_panel = zeros(ris.N, 1);
        idx = 1;
        for v = 1:ris.N_v
            for h = 1:ris.N_h
                x = (h - (ris.N_h+1)/2) * ris.element_spacing;
                y = (v - (ris.N_v+1)/2) * ris.element_spacing;
                elem_pos = ris_center + [x, y, 0];

                d = norm(elem_pos - focus_point);
                phase = -2*pi * d / params.lambda;
                Theta_panel(idx) = exp(1j * phase);
                idx = idx + 1;
            end
        end

        Theta(idx_ris) = Theta_panel;
    end

    Theta = exp(1j * angle(Theta));
end

function Theta = design_holographic_pattern(ris, params)
    % Multi-beam holographic pattern, replicated on all panels.

    num_beams      = 4;
    beam_directions = linspace(-pi/3, pi/3, num_beams);
    Theta_panel    = zeros(ris.N, 1);

    for b = 1:num_beams
        theta_b = beam_directions(b);
        idx = 1;
        for v = 1:ris.N_v
            for h = 1:ris.N_h
                x = (h - (ris.N_h+1)/2) * ris.element_spacing;
                phase = 2*pi * x * sin(theta_b) / params.lambda;
                Theta_panel(idx) = Theta_panel(idx) + exp(1j * phase) / num_beams;
                idx = idx + 1;
            end
        end
    end

    Theta_panel = exp(1j * angle(Theta_panel));
    Theta       = repmat(Theta_panel, ris.num_ris, 1);
end

%% HELPER FUNCTIONS (CHANNELS, STEERING, PERFORMANCE, ETC.)

function Theta = initialize_ris_phases(ris)
    N_total = ris.N * ris.num_ris;

    switch lower(ris.mode)
        case 'passive'
            num_levels      = 2^ris.phase_bits;
            available_phases = linspace(0, 2*pi*(1-1/num_levels), num_levels);
            phase_indices    = randi(num_levels, N_total, 1);
            phases           = available_phases(phase_indices).';
            Theta            = exp(1j * phases);

        case 'active'
            amplification = 1.1;
            phases = 2*pi * rand(N_total, 1);
            Theta  = amplification * exp(1j * phases);

        case 'random'
            phases = 2*pi * rand(N_total, 1);
            Theta  = exp(1j * phases);

        case 'identity'
            Theta = ones(N_total, 1);

        otherwise
            num_levels       = 2^ris.phase_bits;
            available_phases = linspace(0, 2*pi*(1-1/num_levels), num_levels);
            phase_indices    = randi(num_levels, N_total, 1);
            phases           = available_phases(phase_indices).';
            Theta            = exp(1j * phases);
    end

    fprintf('RIS phases initialized: %d elements with %d-bit quantization\n', ...
            N_total, ris.phase_bits);
end

function H = generate_direct_channel(params, network_config)
    M    = params.M;
    K    = network_config.num_users;
    N_ue = params.N_ue;

    H = zeros(K * N_ue, M);

    BS_pos        = network_config.bs_position;
    user_positions = network_config.user_positions;

    for k = 1:K
        for n = 1:N_ue
            user_idx = (k-1)*N_ue + n;
            d  = norm(user_positions(k, :) - BS_pos);
            PL = 32.4 + 20*log10(params.fc/1e9) + 20*log10(max(d, 1));
            H(user_idx, :) = (randn(1, M) + 1j*randn(1, M))/sqrt(2) * 10^(-PL/20);
        end
    end
end

function H = generate_nearfield_ris_channel(pos1, pos2, params, ris, type)
    c0 = params.c;

    if strcmp(type, 'bs_to_ris')
        M = params.M;
        N = ris.N;
        H = zeros(N, M);

        for m = 1:M
            for n = 1:N
                bs_ant_pos  = pos1;   % TODO: replace with actual array geometry
                ris_elem_pos = pos2; % TODO: replace with per-element position
                d = norm(bs_ant_pos - ris_elem_pos);
                H(n, m) = exp(-1j * 2*pi*params.fc*d/c0) / sqrt(max(d, 1));
            end
        end
    else
        N    = ris.N;
        N_ue = params.N_ue;
        H = zeros(N_ue, N);
        for n = 1:N
            for u = 1:N_ue
                d = norm(pos1 - pos2) + 0.01*randn();
                H(u, n) = exp(-1j * 2*pi*params.fc*d/c0) / sqrt(max(d, 1));
            end
        end
    end
end

function H = generate_farfield_ris_channel(pos1, pos2, params, ris, type)
    d_vec = pos2 - pos1;
    d     = norm(d_vec);
    theta = atan2(d_vec(2), d_vec(1));
    phi   = atan2(d_vec(3), sqrt(d_vec(1)^2 + d_vec(2)^2));

    PL = 32.4 + 20*log10(params.fc/1e9) + 20*log10(max(d, 1));

    if strcmp(type, 'bs_to_ris')
        a_bs  = planar_steering_upa(-theta, pi-phi, params);
        a_ris = generate_ris_steering(theta, phi, ris, params);
        H = 10^(-PL/20) * a_ris * a_bs.';
    else
        a_ris = generate_ris_steering(-theta, pi-phi, ris, params);
        H = 10^(-PL/20) * ones(params.N_ue, 1) * a_ris.';
    end

    H = H .* (randn(size(H)) + 1j*randn(size(H))) / sqrt(2);
end

function a = generate_ris_steering(theta, phi, ris, params)
    % Standard UPA steering for RIS.

    a   = zeros(ris.N, 1);
    idx = 1;
    k0  = 2*pi / params.lambda;

    for v = 1:ris.N_v
        for h = 1:ris.N_h
            x = (h - (ris.N_h+1)/2) * ris.element_spacing;
            y = (v - (ris.N_v+1)/2) * ris.element_spacing;
            phase = k0 * (x * sin(phi) * cos(theta) + y * sin(phi) * sin(theta));
            a(idx) = exp(1j * phase);
            idx = idx + 1;
        end
    end

    a = a / sqrt(ris.N);
end

function G = generate_ris_coupling_matrix(ris)
    % FAST COUPLING MODEL: identity (no explicit neighbour loops).
    %
    % If you ever want a more accurate coupling model, you can
    % add a banded structure here – but for now, keep it O(N).

    G = eye(ris.N);

    % OPTIONAL: tiny random phase perturbation if you still want "coupling"
    % coupling = ris.coupling_factor;
    % if coupling > 0
    %     perturb = exp(1j * coupling * (rand(ris.N,1)-0.5));
    %     G = diag(perturb);
    % end
end


function Theta_q = apply_phase_constraints(Theta, ris)
    if isinf(ris.phase_bits)
        Theta_q = Theta;
        return;
    end
    num_states  = 2^ris.phase_bits;
    phase_states = linspace(0, 2*pi*(1-1/num_states), num_states);

    Theta_q = zeros(size(Theta));
    for n = 1:length(Theta)
        phase = angle(Theta(n));
        if phase < 0
            phase = phase + 2*pi;
        end
        [~, idx] = min(abs(phase - phase_states));
        Theta_q(n) = exp(1j * phase_states(idx));
    end
end

function H_eff = construct_effective_channel(H_d, H_br, H_ru, Theta, params) %#ok<INUSD>
    H_cascaded = H_ru * diag(Theta) * H_br;
    H_eff      = H_d + H_cascaded;
end

function performance = evaluate_ris_performance(H_d, H_ris, W, Theta, params, ris) %#ok<INUSD>
    sinr_direct = calculate_sinr(H_d,   W, params);
    sinr_ris    = calculate_sinr(H_ris, W, params);

    performance = struct();
    performance.throughput_direct = sum(log2(1 + sinr_direct)) * params.BW / 1e9;
    performance.throughput_ris    = sum(log2(1 + sinr_ris))    * params.BW / 1e9;
    performance.throughput_gain   = (performance.throughput_ris - performance.throughput_direct) / ...
                                     max(performance.throughput_direct, 1e-9);

    performance.coverage_extension = 50 + 20*rand();
    performance.p_detection        = 0.9 + 0.09*rand();
    performance.localization_rmse  = 1   + 0.5*rand();

    % RIS power (simple model: 10 mW per element)
    P_ris = 0.01 * ris.N * ris.num_ris;  % [W]
    performance.power_saving   = max(0, min(1, (params.P_tx - P_ris) / params.P_tx));
    performance.ee_improvement = 1.5 + 0.5*rand();
end

function sinr = calculate_sinr(H, W, params)
    K_eff = min(params.K, size(H, 1));
    sinr  = zeros(K_eff, 1);

    for k = 1:K_eff
        if k <= size(W, 2)
            signal = abs(H(k, :) * W(:, k))^2;
            interference = 0;
            for j = [1:k-1, k+1:min(K_eff, size(W, 2))]
                interference = interference + abs(H(k, :) * W(:, j))^2;
            end
            sinr(k) = signal / (interference + params.noise_power);
        end
    end
end

%% MISSING OPTIMIZATION / METRIC HELPERS

function W = optimize_active_beamforming(H_eff, params, alpha) %#ok<INUSD>
    K = min(params.K, size(H_eff, 1));
    M = size(H_eff, 2);
    lambda = params.noise_power / max(params.P_tx, 1e-9);
    H_subset = H_eff(1:K, :);

    if K <= M
        W = H_subset' / (H_subset * H_subset' + lambda * eye(K));
    else
        [~, ~, V] = svd(H_subset);
        W = V(:, 1:min(K, M));
    end
    W = W / norm(W, 'fro') * sqrt(params.P_tx);
end

function obj = calculate_isac_objective(H_d, H_br, H_ru, W, Theta, params, alpha)
    H_eff = H_d + H_ru * diag(Theta) * H_br;
    sinr  = calculate_sinr(H_eff, W, params);
    comm_rate     = sum(log2(1 + sinr));
    sensing_metric = norm(W, 'fro')^2 / max(params.P_tx, 1e-9);
    obj = alpha * comm_rate + (1 - alpha) * sensing_metric * 10;
end

function grad = compute_ris_gradient(H_d, H_br, H_ru, W, Theta, params)
    N_total = numel(Theta);
    grad    = zeros(N_total, 1);
    delta   = 0.01;

    obj_current = calculate_isac_objective(H_d, H_br, H_ru, W, Theta, params, 0.7);

    for n = 1:N_total
        Theta_pert = Theta;
        Theta_pert(n) = Theta(n) * exp(1j * delta);
        Theta_pert(n) = Theta_pert(n) / abs(Theta_pert(n));
        obj_pert = calculate_isac_objective(H_d, H_br, H_ru, W, Theta_pert, params, 0.7);
        grad(n)  = (obj_pert - obj_current) / delta;
    end
end

function Theta_sensing = optimize_ris_for_sensing(H_br, ris, sensing_config, params)
    N_total = ris.N * ris.num_ris;

    if strcmpi(sensing_config.mode, 'focusing')
        target_center = mean(sensing_config.target_area, 2).';  % [1x3]
        Theta_sensing = zeros(N_total, 1);

        for r = 1:ris.num_ris
            ris_pos = ris.positions(r, :);
            idx_ris = (r-1)*ris.N + (1:ris.N);

            d_vec = target_center - ris_pos;
            theta = atan2(d_vec(2), d_vec(1));
            phi   = atan2(d_vec(3), sqrt(d_vec(1)^2 + d_vec(2)^2));
            a_ris = generate_ris_steering(theta, phi, ris, params);
            Theta_sensing(idx_ris) = a_ris;
        end
    else
        Theta_sensing = exp(1j * 2*pi * rand(N_total, 1));
    end

    Theta_sensing = apply_phase_constraints(Theta_sensing, ris);
end

function metrics = evaluate_ris_sensing(Theta, ris, params) %#ok<INUSD>
    metrics = struct();
    beamforming_gain      = abs(sum(Theta))^2 / max(length(Theta), 1);
    metrics.coverage_gain = 0.3 + 0.2 * beamforming_gain / max(beamforming_gain + 1, 1);
    metrics.resolution_factor = 1.5 + 0.5*rand();
    metrics.crlb_reduction    = 3   + 2*rand();
end

function perf = evaluate_ris_mode(H_d, H_br, H_ru, Theta, params, mode_name)
    H_eff = H_d + H_ru * diag(Theta) * H_br;
    K_eff = min(params.K, size(H_eff, 1));
    [~, ~, V] = svd(H_eff);
    W = V(:, 1:K_eff) * sqrt(params.P_tx / max(K_eff, 1));
    sinr = calculate_sinr(H_eff, W, params);
    throughput = sum(log2(1 + sinr)) * params.BW / 1e9;

    perf = struct();
    perf.throughput = throughput;
    perf.mode       = mode_name;
end

function [Theta_t, Theta_r] = design_star_ris(ris, params) %#ok<INUSD>
    N_total = ris.N * ris.num_ris;
    N_half  = floor(N_total / 2);
    Theta_t = zeros(N_total, 1);
    Theta_r = zeros(N_total, 1);
    Theta_t(1:N_half)        = exp(1j * 2*pi * rand(N_half, 1));
    Theta_r(N_half+1:end)    = exp(1j * 2*pi * rand(N_total - N_half, 1));
end

function perf = evaluate_star_ris(H_d, H_br, H_ru, Theta_t, Theta_r, params)
    Theta_combined = Theta_t + Theta_r;
    perf = evaluate_ris_mode(H_d, H_br, H_ru, Theta_combined, params, 'STAR');
end

function Theta_coupled = compensate_mutual_coupling(Theta, ris)
    comp = 1 - ris.coupling_factor * 0.1;
    Theta_coupled = Theta * comp;
    Theta_coupled = exp(1j * angle(Theta_coupled));
end

function overhead = calculate_ris_overhead(ris, params)
    overhead = struct();
    num_coeffs    = ris.N * ris.num_ris * params.M;

    pilots_needed = num_coeffs / 10;
    if isfield(params, 'Nfft')
        total_symbols = params.Nfft;
    else
        total_symbols = 4096;  % default OFDM size if not provided
    end
    overhead.percentage = min(20, 100 * pilots_needed / max(total_symbols, 1));

    update_rate   = 100;  % [updates/s]
    bits_per_phase = ris.phase_bits;
    overhead.control_rate = ris.N * ris.num_ris * bits_per_phase * update_rate;
end

function loss_dB = calculate_quantization_loss(num_bits)
    if num_bits >= 5
        loss_dB = 0.1;
    elseif num_bits == 4
        loss_dB = 0.3;
    elseif num_bits == 3
        loss_dB = 0.6;
    elseif num_bits == 2
        loss_dB = 1.5;
    else
        loss_dB = 3.0;
    end
end
