function slot_data = generate_nr_slot(params, dmrs_config, csi_rs_config)
    % GENERATE_NR_SLOT - Generate one NR slot with data and reference signals
    
    % Initialize resource grid
    slot_data = zeros(params.Nsc, params.symbols_per_slot);
    
    % Generate random data (16-QAM)
    modulation_order = 4;  % 16-QAM
    num_bits = params.Nsc * params.symbols_per_slot * modulation_order;
    data_bits = randi([0 1], num_bits, 1);
    data_symbols = qammod(data_bits, 2^modulation_order, 'InputType', 'bit');
    data_symbols = reshape(data_symbols, params.Nsc, params.symbols_per_slot);
    
    % Place data symbols
    slot_data = data_symbols;
    
    % Overwrite with DMRS on configured symbols
    dmrs_sequence = generate_dmrs_sequence(params.Nsc, dmrs_config);
    for symbol_idx = dmrs_config.symbols
        slot_data(:, symbol_idx+1) = dmrs_sequence;  % +1 for MATLAB indexing
    end
    
    % Overwrite with CSI-RS if scheduled
    if mod(0, csi_rs_config.periodicity) == csi_rs_config.slot_offset
        csi_rs_sequence = generate_csi_rs_sequence(params.Nsc, csi_rs_config);
        slot_data(:, csi_rs_config.symbol_location+1) = csi_rs_sequence;
    end
    
    % Normalize power
    slot_data = slot_data / sqrt(mean(abs(slot_data(:)).^2));
end

function dmrs_sequence = generate_dmrs_sequence(num_sc, dmrs_config)
    % Generate DMRS sequence (simplified Gold sequence)
    c_init = 2^10 * (14 * 0 + 0 + 1) * (2 * 0 + 1) + 2 * 0 + 0;
    rng(c_init);
    dmrs_bits = randi([0 1], 2*num_sc, 1);
    dmrs_sequence = (1/sqrt(2)) * (1 - 2*dmrs_bits(1:2:end) + ...
                                   1j*(1 - 2*dmrs_bits(2:2:end)));
end

function csi_rs_sequence = generate_csi_rs_sequence(num_sc, csi_rs_config)
    % Generate CSI-RS sequence
    c_init = 2^10 * (14 * 0 + 0 + 1) * (2 * 0 + 1) + 2^4 * 0 + 0;
    rng(c_init);
    csi_bits = randi([0 1], 2*num_sc, 1);
    csi_rs_sequence = (1/sqrt(2)) * (1 - 2*csi_bits(1:2:end) + ...
                                     1j*(1 - 2*csi_bits(2:2:end)));
end