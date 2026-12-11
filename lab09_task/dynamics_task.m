function [tau, passed] = dynamics_task()
    p = robot_parameters();
    q = [pi/6; pi/3];
    dq = [0.5; -0.2];
    ddq = [0.1; 0.1];
    tau = student_inverse_dynamics(q, dq, ddq, p);
    [passed, reference] = dynamics_verifier(q, dq, ddq, p, tau);
    fprintf('Calculated torque: [%f, %f] Nm\n', tau(1), tau(2));
    fprintf('Reference torque:  [%f, %f] Nm\n', reference(1), reference(2));
    assert(isscalar(passed) && passed, 'Torque differs from the reference');
    fprintf('SUCCESS: Your result matches the reference!\n');
end
