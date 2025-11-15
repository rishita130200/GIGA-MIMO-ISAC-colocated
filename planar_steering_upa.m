function a = planar_steering_upa(theta, phi, params)
    % PLANAR_STEERING_UPA - Generate planar wave steering vector for UPA
    %
    % Inputs:
    %   theta - azimuth angle (rad)
    %   phi - elevation angle (rad)
    %   params - system parameters
    
    M_h = params.M_h;
    M_v = params.M_v;
    d = params.d;
    lambda = params.lambda;
    
    % Wave vector components
    kx = 2*pi/lambda * sin(phi) * cos(theta);
    ky = 2*pi/lambda * sin(phi) * sin(theta);
    
    % Generate array response
    a = zeros(M_h * M_v, 1);
    idx = 1;
    
    for v = 1:M_v
        for h = 1:M_h
            % Element position relative to center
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