function check_dynamics()
    p = robot_parameters();
    previous_rng = rng;
    restore_rng = onCleanup(@() rng(previous_rng));
    rng(202627);
    for i = 1:24
        q = (2*rand(2,1)-1)*pi;
        dq = 2*rand(2,1)-1;
        ddq = 2*rand(2,1)-1;
        if i <= 4
            dq = zeros(2,1);
            ddq = zeros(2,1);
            q = [(i-1)*pi/2; 0];
        end
        tau = student_inverse_dynamics(q, dq, ddq, p);
        [passed, reference] = dynamics_verifier(q, dq, ddq, p, tau);
        assert(isscalar(passed) && passed && max(abs(tau-reference)) < 1e-4, ...
               'Case %d failed: maximum torque error %.6g Nm', i, max(abs(tau-reference)));
    end
    fprintf('PASS: 24 inverse-dynamics cases.\n');
end
