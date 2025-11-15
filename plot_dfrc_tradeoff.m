function plot_dfrc_tradeoff(H_channel, params)
    % PLOT_DFRC_TRADEOFF - Generate Pareto frontier for comm vs sensing
    
    % Sweep through different alpha values
    alpha_values = 0:0.1:1;
    sum_rates = zeros(length(alpha_values), 1);
    crlb_values = zeros(length(alpha_values), 1);
    
    % For demonstration, use simplified values
    % In practice, you'd run full optimization for each alpha
    for idx = 1:length(alpha_values)
        alpha = alpha_values(idx);
        
        % Simplified trade-off calculation
        % Communication performance increases with alpha
        sum_rates(idx) = 50 + 50 * alpha + 10*randn();  % Example values
        
        % Sensing performance decreases with alpha (CRLB increases)
        crlb_values(idx) = 0.1 + 2 * (1 - alpha)^2;  % Example values
    end
    
    % Plot the trade-off curve
    plot(sum_rates, crlb_values, 'b-o', 'LineWidth', 2, 'MarkerSize', 6);
    xlabel('Sum Rate (bps/Hz)');
    ylabel('CRLB (m²)');
    title('Communication-Sensing Trade-off');
    grid on;
    
    % Mark the current operating point (alpha = 0.7)
    current_idx = find(alpha_values == 0.7);
    if ~isempty(current_idx)
        hold on;
        plot(sum_rates(current_idx), crlb_values(current_idx), ...
            'r*', 'MarkerSize', 12, 'LineWidth', 2);
        text(sum_rates(current_idx), crlb_values(current_idx), ...
            '  Operating point (α=0.7)', 'Color', 'r', 'FontWeight', 'bold');
        hold off;
    end
    
    % Annotations
    text(sum_rates(1), crlb_values(1), ' α=0 (Sensing only)', ...
        'HorizontalAlignment', 'left');
    text(sum_rates(end), crlb_values(end), ' α=1 (Comm only)', ...
        'HorizontalAlignment', 'right');
end
