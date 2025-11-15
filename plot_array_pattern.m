%% VISUALIZATION_FUNCTIONS.m - Plotting and visualization utilities

function plot_array_pattern(w_beam, antenna_positions, params)
    % PLOT_ARRAY_PATTERN - Visualize beampattern
    
    % Angle range
    theta = -90:1:90;
    phi = 0;  % Fixed elevation
    
    % Calculate pattern
    pattern = zeros(length(theta), 1);
    for idx = 1:length(theta)
        a = planar_steering_upa(theta(idx)*pi/180, phi, params);
        pattern(idx) = abs(w_beam' * a)^2;
    end
    
    % Convert to dB
    pattern_dB = 10*log10(pattern / max(pattern));
    
    % Plot
    plot(theta, pattern_dB, 'LineWidth', 2);
    xlabel('Angle (degrees)');
    ylabel('Gain (dB)');
    title('Array Pattern');
    grid on;
    ylim([-40, 0]);
    
    % Mark beamwidth
    idx_3dB = find(pattern_dB >= -3);
    if ~isempty(idx_3dB)
        beamwidth = theta(idx_3dB(end)) - theta(idx_3dB(1));
        text(0, -35, sprintf('Beamwidth: %.1f°', beamwidth));
    end
end

function plot_channel_response(H_channel, params)
    % PLOT_CHANNEL_RESPONSE - Visualize channel matrix
    
    figure('Position', [100, 100, 1200, 400]);
    
    % Subplot 1: Channel magnitude
    subplot(1,3,1);
    imagesc(abs(H_channel));
    colorbar;
    xlabel('BS Antennas');
    ylabel('Users');
    title('Channel Magnitude');
    
    % Subplot 2: Singular values
    subplot(1,3,2);
    [~, S, ~] = svd(H_channel);
    singular_values = diag(S);
    semilogy(singular_values, 'o-', 'LineWidth', 2);
    xlabel('Singular Value Index');
    ylabel('Magnitude');
    title('Channel Singular Values');
    grid on;
    
    % Subplot 3: Condition number over subcarriers
    subplot(1,3,3);
    if size(H_channel, 3) > 1
        cond_num = zeros(params.Nsc, 1);
        for sc = 1:params.Nsc
            H_sc = H_channel(:, :, sc);
            cond_num(sc) = cond(H_sc);
        end
        plot(cond_num);
        xlabel('Subcarrier');
        ylabel('Condition Number');
        title('Frequency Selectivity');
    end
end

function create_summary_table(params, results)
    % CREATE_SUMMARY_TABLE - Generate performance summary table
    
    fprintf('\n┌─────────────────────────────────────────────┐\n');
    fprintf('│         PERFORMANCE SUMMARY TABLE           │\n');
    fprintf('├─────────────────────────────────────────────┤\n');
    fprintf('│ METRIC                  │ VALUE            │\n');
    fprintf('├─────────────────────────────────────────────┤\n');
    fprintf('│ Throughput              │ %6.1f Gbps      │\n', results.throughput);
    fprintf('│ Spectral Efficiency     │ %6.1f bps/Hz    │\n', results.spectral_eff);
    fprintf('│ Average SINR            │ %6.1f dB        │\n', results.avg_sinr);
    fprintf('│ 5%%-tile User Rate      │ %6.1f Mbps      │\n', results.worst_user_rate);
    fprintf('│ Range Accuracy (CRLB)   │ %6.2f m         │\n', results.range_accuracy);
    fprintf('│ Velocity Accuracy       │ %6.2f m/s       │\n', results.velocity_accuracy);
    fprintf('│ Angular Resolution      │ %6.2f°         │\n', results.angle_accuracy);
    fprintf('│ Near-field Users        │ %3d/%d           │\n', results.near_field_count, params.K);
    fprintf('│ Processing Latency      │ %6.1f ms        │\n', results.latency);
    fprintf('└─────────────────────────────────────────────┘\n\n');
end