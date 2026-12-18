function dx = quad_deriv(x, Fcmd, p)
% Durum: [px py pz  vx vy vz  phi theta psi  p q r  F1 F2 F3 F4]'
pos = x(1:3); vel = x(4:6);
phi = x(7); theta = x(8); psi = x(9);
pqr = x(10:12);
Fm  = x(13:16);

T = sum(Fm);
La = p.L/sqrt(2);
taux = La*( Fm(1) - Fm(2) - Fm(3) + Fm(4));
tauy = La*(-Fm(1) - Fm(2) + Fm(3) + Fm(4));
tauz = p.kyaw*(-Fm(1) + Fm(2) - Fm(3) + Fm(4));

cphi=cos(phi); sphi=sin(phi);
cth=cos(theta); sth=sin(theta);
cpsi=cos(psi); spsi=sin(psi);

% ZYX Euler donusum matrisi (body -> world)
R = [cpsi*cth, cpsi*sth*sphi-spsi*cphi, cpsi*sth*cphi+spsi*sphi;
     spsi*cth, spsi*sth*sphi+cpsi*cphi, spsi*sth*cphi-cpsi*sphi;
     -sth,      cth*sphi,                cth*cphi];

Fworld = R*[0;0;T];
accel  = Fworld/p.m - [0;0;p.g] - (p.kd_trans/p.m)*vel;

pp=pqr(1); qq=pqr(2); rr=pqr(3);
phidot   = pp + qq*sphi*tan(theta) + rr*cphi*tan(theta);
thetadot = qq*cphi - rr*sphi;
psidot   = (qq*sphi + rr*cphi)/cth;

pdot = (taux - (p.Izz-p.Iyy)*qq*rr)/p.Ixx;
qdot = (tauy - (p.Ixx-p.Izz)*pp*rr)/p.Iyy;
rdot = (tauz - (p.Iyy-p.Ixx)*pp*qq)/p.Izz;

Fdot = (Fcmd - Fm)/p.tau_motor;  % motorlarda birinci derece gecikme

dx = [vel; accel; phidot; thetadot; psidot; pdot; qdot; rdot; Fdot];
end
