function g = init_gains()
% Butun PID kazanclari burada. Testler arasinda bu degerleri degistirip
% run_quad_pid_test.m dosyasini tekrar calistirin.
mkpid = @(Kp,Ki,Kd) struct('Kp',Kp,'Ki',Ki,'Kd',Kd,'integ',0,'prevErr',0);

% --- Dis donguler ---
g.z     = mkpid(8.0, 2.0, 6.0);    % irtifa -> itki (thrust) duzeltmesi
g.x     = mkpid(0.25, 0.02, 0.4);  % x konumu -> pitch aci referansi
g.y     = mkpid(0.25, 0.02, 0.4);  % y konumu -> roll aci referansi

% --- Tutum (attitude) aci donguleri ---
g.phi   = mkpid(5.0, 0.0, 0.0);    % roll aci -> roll rate referansi
g.theta = mkpid(5.0, 0.0, 0.0);    % pitch aci -> pitch rate referansi
g.psi   = mkpid(3.0, 0.0, 0.0);    % yaw aci -> yaw rate referansi

% --- Ic hiz (rate) donguleri ---
g.p     = mkpid(0.08, 0.0, 0.0022); % roll rate -> roll tork
g.q     = mkpid(0.08, 0.0, 0.0022); % pitch rate -> pitch tork
g.r     = mkpid(0.15, 0.0, 0.005);  % yaw rate -> yaw tork
end
