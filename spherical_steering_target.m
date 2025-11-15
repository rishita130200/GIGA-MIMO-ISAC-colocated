function a_target = spherical_steering_target(target_pos, BS_pos, params)
    % SPHERICAL_STEERING_TARGET - Near-field spherical wave steering
    
    M = params.M;
    a_target = zeros(M, 1);
    
    idx = 1;
    for v = 1:params.M_v
        for h = 1:params.M_h
            x = (h - (params.M_h+1)/2) * params.d;
            y = (v - (params.M_v+1)/2) * params.d;
            ant_pos = BS_pos + [x, y, 0];
            
            r = norm(target_pos - ant_pos);
            a_target(idx) = exp(-1j*2*pi*params.fc*r/params.c);
            idx = idx + 1;
        end
    end
    
    a_target = a_target / norm(a_target);
end