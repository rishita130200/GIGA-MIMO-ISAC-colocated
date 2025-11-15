%% 3GPP_CHANNEL_FUNCTIONS.m - 3GPP TR 38.901 Channel Model Implementation
% Implements UMi, UMa, and InH scenarios with near/far field support

function [H_full, channel_params] = generate_3gpp_channel_colocated(params, BS_pos, UE_positions)
    % GENERATE_3GPP_CHANNEL_DETAILED - Full 3GPP TR 38.901 implementation
    %
    % Supports:
    % - LOS/NLOS probabilistic modeling
    % - Cluster-based spatial channel model
    % - Near-field spherical wave propagation
    % - Frequency-dependent channel (beam squint aware)
    
    M = params.M;
    K = params.K;
    N_ue = params.N_ue;
    Nsc = params.Nsc;
    fc = params.fc;
    
    % Initialize output
    H_full = zeros(K*N_ue, M, Nsc);
    channel_params = struct();
    
    % Scenario parameters (Table 7.4.1-1)
    scenario = 'UMi';  % Urban Micro
    
    % Get scenario-specific parameters
    [scenario_params] = get_3gpp_scenario_params(scenario, fc);
    
    for k = 1:K
        % User distance and angles
        UE_pos = UE_positions(k, :);
        d_2D = norm(UE_pos(1:2) - BS_pos(1:2));
        d_3D = norm(UE_pos - BS_pos);
        
        % LOS probability (Table 7.4.2-1)
        if strcmp(scenario, 'UMi')
            if d_2D <= 18
                P_LOS = 1;
            else
                P_LOS = 18/d_2D + exp(-d_2D/36) * (1 - 18/d_2D);
            end
        end
        
        % Determine LOS/NLOS
        is_LOS = rand() < P_LOS;
        channel_params.LOS(k) = is_LOS;
        
        % Path loss (Section 7.4.1)
        PL = calculate_3gpp_pathloss(d_2D, d_3D, fc, scenario, is_LOS);
        channel_params.pathloss_dB(k) = PL;
        
        % Shadow fading (Table 7.4.1-1)
        if is_LOS
            sigma_SF = scenario_params.sigma_SF_LOS;
        else
            sigma_SF = scenario_params.sigma_SF_NLOS;
        end
        SF = sigma_SF * randn();
        channel_params.shadow_fading_dB(k) = SF;
        
        % Generate clusters (Section 7.5)
        clusters = generate_3gpp_clusters(scenario, is_LOS, d_2D, fc);
        
        % Generate channel for each UE antenna
        for n = 1:N_ue
            H_user = zeros(M, Nsc);
            
            % Process each cluster
            for c = 1:clusters.N_cluster
                % Cluster parameters
                tau_n = clusters.delays(c);
                P_n = clusters.powers(c);
                AoA = clusters.AoA(c);
                ZoA = clusters.ZoA(c);
                AoD = clusters.AoD(c);
                ZoD = clusters.ZoD(c);
                
                % Number of rays per cluster (typically 20)
                M_ray = 20;
                
                for ray = 1:M_ray
                    % Ray-specific angles (add cluster angle spread)
                    AoA_ray = AoA + scenario_params.cAS * randn();
                    ZoA_ray = ZoA + scenario_params.cZS * randn();
                    
                    % Complex gain
                    alpha = (randn() + 1j*randn()) / sqrt(2);
                    alpha = alpha * sqrt(P_n/M_ray) * 10^(-(PL+SF)/20);
                    
                    % Generate steering vectors for each subcarrier
                    for sc = 1:Nsc
                        % Frequency for this subcarrier
                        f_sc = fc + (sc - Nsc/2) * params.SCS;
                        
                        % Check near/far field
                        if d_3D < params.near_field_boundary
                            % Near-field: spherical wave
                            a_rx = generate_spherical_steering(UE_pos, BS_pos, ...
                                params.M_h, params.M_v, params.d, f_sc, params.c);
                        else
                            % Far-field: planar wave  
                            a_rx = generate_planar_steering_3gpp(AoA_ray, ZoA_ray, ...
                                params.M_h, params.M_v, params.d, f_sc, params.c);
                        end
                        
                        % Add contribution with delay
                        phase_shift = exp(-1j*2*pi*f_sc*tau_n);
                        H_user(:, sc) = H_user(:, sc) + ...
                            alpha * phase_shift * a_rx;
                    end
                end
            end
            
            % Store in full channel matrix
            H_full((k-1)*N_ue + n, :, :) = H_user;
        end
    end
    
    % Average across subcarriers for wideband precoding
    channel_params.H_avg = mean(H_full, 3);
end

function scenario_params = get_3gpp_scenario_params(scenario, fc)
    % GET_3GPP_SCENARIO_PARAMS - Parameters from TR 38.901 Tables
    
    scenario_params = struct();
    
    switch scenario
        case 'UMi'
            % Urban Micro - Street Canyon (Table 7.5-6)
            scenario_params.DS = 7.82e-9;        % Delay spread
            scenario_params.ASD = 15;            % Azimuth spread departure
            scenario_params.ASA = 22;            % Azimuth spread arrival  
            scenario_params.ZSA = 7;             % Zenith spread arrival
            scenario_params.ZSD = 3;             % Zenith spread departure
            scenario_params.cAS = 2;             % Cluster ASA
            scenario_params.cZS = 3;             % Cluster ZSA
            scenario_params.K_factor = 9;        % Rician K-factor (dB)
            scenario_params.sigma_SF_LOS = 4;    % Shadow fading std LOS
            scenario_params.sigma_SF_NLOS = 7.82; % Shadow fading std NLOS
            
        case 'UMa'
            % Urban Macro (Table 7.5-6)
            scenario_params.DS = 7.03e-9;
            scenario_params.ASD = 10;
            scenario_params.ASA = 22;
            scenario_params.ZSA = 7;
            scenario_params.ZSD = 3;
            scenario_params.cAS = 2;
            scenario_params.cZS = 3;
            scenario_params.K_factor = 9;
            scenario_params.sigma_SF_LOS = 4;
            scenario_params.sigma_SF_NLOS = 6;
            
        case 'InH'
            % Indoor Hotspot (Table 7.5-6)
            scenario_params.DS = 3.91e-9;
            scenario_params.ASD = 5;
            scenario_params.ASA = 17;
            scenario_params.ZSA = 6;
            scenario_params.ZSD = 3;
            scenario_params.cAS = 1.5;
            scenario_params.cZS = 1.5;
            scenario_params.K_factor = 7;
            scenario_params.sigma_SF_LOS = 3;
            scenario_params.sigma_SF_NLOS = 8.03;
    end
end

function PL = calculate_3gpp_pathloss(d_2D, d_3D, fc, scenario, is_LOS)
    % CALCULATE_3GPP_PATHLOSS - Path loss per TR 38.901 Section 7.4.1
    
    fc_GHz = fc / 1e9;
    
    switch scenario
        case 'UMi'
            if is_LOS
                % UMi-LOS (Table 7.4.1-1)
                PL1 = 32.4 + 21*log10(d_3D) + 20*log10(fc_GHz);
                PL2 = 32.4 + 40*log10(d_3D) + 20*log10(fc_GHz) - ...
                      9.5*log10((d_2D)^2 + (25-1.5)^2);
                PL = max(PL1, PL2);
            else
                % UMi-NLOS
                PL = 35.3*log10(d_3D) + 22.4 + 21.3*log10(fc_GHz) - 0.3*(1.5-1.5);
            end
            
        case 'UMa'
            if is_LOS
                % UMa-LOS
                PL1 = 28 + 22*log10(d_3D) + 20*log10(fc_GHz);
                PL2 = 28 + 40*log10(d_3D) + 20*log10(fc_GHz) - ...
                      9*log10((d_2D)^2 + (25-1.5)^2);
                PL = max(PL1, PL2);
            else
                % UMa-NLOS
                PL = 13.54 + 39.08*log10(d_3D) + 20*log10(fc_GHz) - 0.6*(1.5-1.5);
            end
            
        case 'InH'
            if is_LOS
                % InH-LOS
                PL = 32.4 + 17.3*log10(d_3D) + 20*log10(fc_GHz);
            else
                % InH-NLOS  
                PL = 38.3*log10(d_3D) + 17.3 + 24.9*log10(fc_GHz);
            end
    end
end

function clusters = generate_3gpp_clusters(scenario, is_LOS, d_2D, fc)
    % GENERATE_3GPP_CLUSTERS - Generate cluster parameters per Section 7.5
    
    % Number of clusters (Table 7.5-3)
    if is_LOS
        N_cluster = 12;
    else
        N_cluster = 19;
    end
    
    clusters = struct();
    clusters.N_cluster = N_cluster;
    
    % Generate cluster delays (exponential)
    r_tau = 2.8;  % Delay scaling (scenario-dependent)
    tau_prime = sort(exprnd(r_tau, N_cluster, 1));
    clusters.delays = tau_prime * 1e-9;  % Convert to seconds
    
    % Generate cluster powers (exponential decay)
    Z_n = randn(N_cluster, 1) * 3;  % Shadow fading per cluster
    P_prime = exp(-tau_prime/r_tau) .* 10.^(-Z_n/10);
    clusters.powers = P_prime / sum(P_prime);  % Normalize
    
    % Generate cluster angles (wrapped Gaussian)
    C_phi = 1.273;  % Cluster angle spread (degrees)
    clusters.AoA = 2*sqrt(C_phi) * randn(N_cluster, 1);
    clusters.ZoA = sqrt(C_phi) * randn(N_cluster, 1);
    clusters.AoD = sqrt(C_phi) * randn(N_cluster, 1);
    clusters.ZoD = 0.5*sqrt(C_phi) * randn(N_cluster, 1);
    
    % Add LOS component if applicable
    if is_LOS
        % Rician K-factor
        K_dB = 9;  % From scenario parameters
        K = 10^(K_dB/10);
        
        % Scale NLOS clusters
        clusters.powers = clusters.powers / (K + 1);
        
        % Add LOS as first cluster
        clusters.powers(1) = clusters.powers(1) + K/(K+1);
        clusters.delays(1) = d_2D / 3e8;  % Direct path delay
        
        % LOS angles (direct path)
        clusters.AoA(1) = 0;
        clusters.ZoA(1) = 0;
        clusters.AoD(1) = 0;
        clusters.ZoD(1) = 0;
    end
end

function a = generate_planar_steering_3gpp(AoA, ZoA, M_h, M_v, d, fc, c)
    % GENERATE_PLANAR_STEERING_3GPP - Planar wave steering vector
    
    lambda = c / fc;
    k = 2*pi/lambda;
    
    % Wave vector components
    kx = k * sin(ZoA) * cos(AoA);
    ky = k * sin(ZoA) * sin(AoA);
    
    % Generate array response
    a = zeros(M_h * M_v, 1);
    idx = 1;
    
    for v = 1:M_v
        for h = 1:M_h
            % Element position
            x = (h - (M_h+1)/2) * d;
            y = (v - (M_v+1)/2) * d;
            
            % Phase
            a(idx) = exp(1j*(kx*x + ky*y));
            idx = idx + 1;
        end
    end
    
    % Normalize
    a = a / sqrt(M_h * M_v);
end

function a = generate_spherical_steering(UE_pos, BS_pos, M_h, M_v, d, fc, c)
    % GENERATE_SPHERICAL_STEERING - Near-field spherical wave steering
    
    M = M_h * M_v;
    a = zeros(M, 1);
    idx = 1;
    
    for v = 1:M_v
        for h = 1:M_h
            % Antenna element position
            x = (h - (M_h+1)/2) * d;
            y = (v - (M_v+1)/2) * d;
            ant_pos = BS_pos + [x, y, 0];
            
            % Distance to UE
            r = norm(UE_pos - ant_pos);
            
            % Spherical wave phase
            a(idx) = exp(-1j*2*pi*fc*r/c);
            idx = idx + 1;
        end
    end
    
    % Normalize
    a = a / sqrt(M);
end
