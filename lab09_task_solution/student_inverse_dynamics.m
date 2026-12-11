function tau = student_inverse_dynamics(q, dq, ddq, p)
    assert(isnumeric(q) && isreal(q) && isequal(size(q), [2, 1]) && all(isfinite(q(:))), 'q must be a finite real (2,1) column');
    assert(isnumeric(dq) && isreal(dq) && isequal(size(dq), [2, 1]) && all(isfinite(dq(:))), 'dq must be a finite real (2,1) column');
    assert(isnumeric(ddq) && isreal(ddq) && isequal(size(ddq), [2, 1]) && all(isfinite(ddq(:))), 'ddq must be a finite real (2,1) column');
    m1 = p.m1; l1 = p.l1; r1 = p.r1; I1 = p.I1;
    m2 = p.m2; l2 = p.l2; r2 = p.r2; I2 = p.I2;
    g = p.g;
    q1 = q(1); q2 = q(2);
    dq1 = dq(1); dq2 = dq(2);
    % ############################################################################
    % BEGIN STUDENT CODE: inverse_dynamics



    b11 = I1 + I2 + m1*r1^2 + m2*(l1^2 + r2^2 + 2*l1*r2*cos(q2));
    b12 = I2 + m2*(r2^2 + l1*r2*cos(q2));
    b22 = I2 + m2*r2^2;
    B = [b11, b12; b12, b22];
    h = -m2*l1*r2*sin(q2);
    C_term = [h*dq2^2 + 2*h*dq1*dq2; -h*dq1^2];
    G = [(m1*r1+m2*l1)*g*cos(q1) + m2*r2*g*cos(q1+q2);
         m2*r2*g*cos(q1+q2)];
    tau = B*ddq + C_term + G;



    % END STUDENT CODE: inverse_dynamics
    % ############################################################################
    assert(isnumeric(B) && isreal(B) && isequal(size(B), [2, 2]) && all(isfinite(B(:))), 'B must be a finite real (2,2) matrix');
    assert(norm(B-B.', 'fro') < 1e-10, 'B must be symmetric');
    assert(isnumeric(C_term) && isreal(C_term) && isequal(size(C_term), [2, 1]) && all(isfinite(C_term(:))), 'C_term must be a finite real (2,1) column');
    assert(isnumeric(G) && isreal(G) && isequal(size(G), [2, 1]) && all(isfinite(G(:))), 'G must be a finite real (2,1) column');
    assert(isnumeric(tau) && isreal(tau) && isequal(size(tau), [2, 1]) && all(isfinite(tau(:))), 'tau must be a finite real (2,1) column');
    assert(norm(tau - (B*ddq + C_term + G)) < 1e-10, 'tau must agree with B*ddq + C_term + G');
end
