function echo_clean = apply_full_duplex_sic(echo_signal, tx_signal, params)
    % APPLY_FULL_DUPLEX_SIC - Full-duplex self-interference cancellation
    %
    % Two-stage SIC: analog + digital
    % Based on "Full Duplex Radios", Bharadia et al., SIGCOMM 2013
    
    % Stage 1: Analog cancellation (RF domain)
    % Models circulator/directional coupler isolation
    analog_isolation = 10^(params.SIC_analog_dB/10);
    residual_si = tx_signal / analog_isolation;
    
    % Echo after analog cancellation
    echo_after_analog = echo_signal - residual_si;
    
    % Stage 2: Digital cancellation (baseband)
    % Additional digital domain cancellation
    digital_isolation = 10^(params.SIC_digital_dB/10);
    
    % Apply digital cancellation
    residual_si_digital = residual_si / digital_isolation;
    echo_clean = echo_after_analog - residual_si_digital;
    
    % Ensure dimensions match
    if size(echo_clean) ~= size(echo_signal)
        echo_clean = echo_clean.';
    end
    
    % Add small noise floor to prevent numerical issues
    noise_floor = 1e-10 * (randn(size(echo_clean)) + 1j*randn(size(echo_clean)));
    echo_clean = echo_clean + noise_floor;
end