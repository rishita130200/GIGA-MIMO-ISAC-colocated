function plot_range_doppler_map(echo_signal, params)
    % PLOT_RANGE_DOPPLER_MAP - Visualize range-Doppler map
    
    % Compute 2D FFT for range-Doppler processing
    Nfft_range = 512;
    Nfft_doppler = 64;
    
    % Range-Doppler processing
    rd_map = fftshift(fft2(echo_signal(:, 1:min(Nfft_doppler, end)), ...
        Nfft_range, Nfft_doppler), 2);
    rd_map_dB = 10*log10(abs(rd_map).^2 + 1e-10);
    
    % Create axis labels
    range_axis = (0:Nfft_range-1) * params.c / (2*params.BW);
    doppler_axis = linspace(-params.SCS/2, params.SCS/2, Nfft_doppler);
    velocity_axis = doppler_axis * params.c / (2*params.fc);
    
    % Plot only relevant range (0-500m)
    range_limit = min(find(range_axis > 500, 1), Nfft_range);
    if isempty(range_limit)
        range_limit = Nfft_range;
    end
    
    % Create the plot
    imagesc(velocity_axis, range_axis(1:range_limit), ...
        rd_map_dB(1:range_limit, :));
    colormap('jet');
    colorbar;
    
    % Labels and formatting
    xlabel('Velocity (m/s)');
    ylabel('Range (m)');
    title('Range-Doppler Map');
    
    % Set color limits for better visualization
    max_val = max(rd_map_dB(:));
    caxis([max_val-40, max_val]);
    
    % Add grid
    grid on;
    set(gca, 'YDir', 'normal');
end