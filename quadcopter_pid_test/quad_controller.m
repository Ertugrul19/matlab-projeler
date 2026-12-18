function [Fcmd, gains] = quad_controller(x, sp, gains, dt, p, usePosCtrl)
% Kademeli (cascade) PID: [konum] -> [aci] -> [aci hizi] -> [tork] -> [motor]
pos = x(1:3); phi = x(7); theta = x(8); psi = x(9); pqr = x(10:12);

% --- Irtifa (altitude) dongusu ---
ez = sp.z - pos(3);
[Tdelta, gains.z] = pid_update(gains.z, ez, dt, -p.m*p.g*0.9, p.m*p.g*1.0);
T = p.m*p.g + Tdelta;              % hover feedforward + PID duzeltmesi
T = min(max(T, 0), 4*p.Fmax);

% --- Konum (x,y) dongusu: acik/kapali secilebilir ---
if usePosCtrl
    ex = sp.x - pos(1);
    ey = sp.y - pos(2);
    [ax_w, gains.x] = pid_update(gains.x, ex, dt, -3, 3);
    [ay_w, gains.y] = pid_update(gains.y, ey, dt, -3, 3);

    ax_b =  ax_w*cos(psi) + ay_w*sin(psi);   % world -> heading-body cevirisi
    ay_b = -ax_w*sin(psi) + ay_w*cos(psi);

    maxTilt = deg2rad(20);
    theta_sp = max(min(ax_b/p.g, maxTilt), -maxTilt);
    phi_sp   = max(min(-ay_b/p.g, maxTilt), -maxTilt);
else
    theta_sp = sp.theta;
    phi_sp   = sp.phi;
end

% --- Tutum aci dongusu -> hiz referansi ---
[p_sp, gains.phi]   = pid_update(gains.phi,   phi_sp   - phi,   dt, -4, 4);
[q_sp, gains.theta] = pid_update(gains.theta, theta_sp - theta, dt, -4, 4);
[r_sp, gains.psi]   = pid_update(gains.psi,   sp.psi   - psi,   dt, -3, 3);

% --- Ic hiz dongusu -> tork ---
[taux, gains.p] = pid_update(gains.p, p_sp - pqr(1), dt, -2, 2);
[tauy, gains.q] = pid_update(gains.q, q_sp - pqr(2), dt, -2, 2);
[tauz, gains.r] = pid_update(gains.r, r_sp - pqr(3), dt, -1, 1);

Fcmd = quad_mixer(T, taux, tauy, tauz, p);
end
