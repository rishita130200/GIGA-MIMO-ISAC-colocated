%% CRLB_FUNCTIONS.m - Cramér-Rao Lower Bound calculations for sensing

function [crlb_range, crlb_velocity, crlb_angle] = calculate_sensing_crlb(W_hybrid, targets, params)
    % CALCULATE_SENSING_CRLB - Compute CRLB for sensing parameters
    %
    % Based on Kay, "Fundamentals of Statistical Signal Processing"
    % and Richards, "Fundamentals of Radar Signal Processing"
    
    % System parameters
    M = params.M;
    Nsc = params.Nsc;
    N_sense = params.symbols_per_slot;
    SNR_sensing = 10;  % Sensing SNR in dB (simplified)
    
    % Initialize CRLB values
    crlb_range = 0;
    crlb_velocity = 0;
    crlb_angle = 0;
    
    for t = 1:targets.num
        % Target parameters
        R = targets.range(t);
        v = targets.velocity(t);
        theta = targets.angle(t) * pi/180;
        
        % Signal-to-noise ratio for this target
        snr = 10^(SNR_sensing/10);
        
        % Fisher Information Matrix elements
        
        % Range CRLB (from bandwidth)
        % σ_R² ≥ c²/(8π²·B²·SNR)
        B = params.BW;
        FIM_range = 8*pi^2*B^2*snr / params.c^2;
        
        % Velocity CRLB (from observation time)
        % σ_v² ≥ λ²/(8π²·T²·SNR)
        T = N_sense / params.SCS;  % Observation time
        FIM_velocity = 8*pi^2*T^2*snr / params.lambda^2;
        
        % Angle CRLB (from array aperture)
        % σ_θ² ≥ 1/(SNR·M·(πd/λ·cos(θ))²)
        d = params.d;
        lambda = params.lambda;
        FIM_angle = snr * M * (pi*d*cos(theta)/lambda)^2;
        
        % CRLB is inverse of Fisher Information
        crlb_range = crlb_range + 1/FIM_range;
        crlb_velocity = crlb_velocity + 1/FIM_velocity;
        crlb_angle = crlb_angle + 1/FIM_angle;
    end
    
    % Average over targets
    crlb_range = crlb_range / targets.num;
    crlb_velocity = crlb_velocity / targets.num;
    crlb_angle = rad2deg(sqrt(crlb_angle / targets.num));
end

function FIM = compute_fisher_information_matrix(params, target_state)
    % COMPUTE_FISHER_INFORMATION_MATRIX - Full FIM for ISAC
    %
    % Computes 4×4 FIM for [range, velocity, azimuth, elevation]
    
    % Target state vector
    R = target_state(1);     % Range
    v = target_state(2);     % Velocity  
    az = target_state(3);    % Azimuth
    el = target_state(4);    % Elevation
    
    % System parameters
    M = params.M;
    BW = params.BW;
    fc = params.fc;
    T = params.symbols_per_slot / params.SCS;
    
    % SNR (simplified)
    snr = 10;  % 10 dB
    
    % Initialize FIM
    FIM = zeros(4, 4);
    
    % Diagonal elements (assuming uncorrelated parameters)
    FIM(1,1) = 8*pi^2*BW^2*snr / params.c^2;           % Range
    FIM(2,2) = 8*pi^2*T^2*fc^2*snr / params.c^2;       % Velocity
    FIM(3,3) = M * snr * (pi*params.d*cos(el)*cos(az)/params.lambda)^2; % Azimuth
    FIM(4,4) = M * snr * (pi*params.d*sin(el)/params.lambda)^2;         % Elevation
    
    % Off-diagonal elements (cross-correlations)
    % Simplified - in practice these depend on waveform design
    FIM(1,2) = 0;  % Range-velocity coupling
    FIM(2,1) = FIM(1,2);
    
    return;
end