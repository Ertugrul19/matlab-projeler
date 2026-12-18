function fly_quad_manual()
% Kumandanla CANLI quadcopter simulasyonu ucur.
%   fly_quad_manual
%
% GERCEKCI MODEL: Kontrolcu, roll/pitch/yaw'i gercek acidan degil,
% MPU6050'nin gurultulu ivme+jiroskop verisinden tamamlayici filtreyle
% (attitude_estimator.m) tahmin ederek ucar - STM32F411+MPU6050 kartinizda
% olacagi gibi. Ekrandaki 3B model yine GERCEK konum/aciyi gosterir (fiziksel
% olarak drone havada nerede/nasil duruyorsa o), bilgi kutusunda ayrica
% MPU6050 tahmini de goruluyor.
%
% Kumanda eksen esleme (test_joystick ile dogrulandi):
AXIS_ROLL = 1; AXIS_PITCH = 2; AXIS_THROTTLE = 3; AXIS_YAW = 4;
SIGN_ROLL = 1; SIGN_PITCH = 1; SIGN_THROTTLE = 1; SIGN_YAW = 1;  % ters calisirsa -1 yap
ARM_BUTTON = 1;   % kumandanda arm/silahlandirma svicci varsayilan buton
QUIT_BUTTON = 3;

DEADZONE    = 0.06;
maxTilt     = deg2rad(20);   % roll/pitch max aci
maxYawRate  = deg2rad(90);   % rad/s
maxClimbRate= 1.5;           % m/s (throttle ortada = irtifa sabit, yukari/asagi = tirman/in)

p     = quad_params();
s     = mpu6050_model();
gains = init_gains_real();
j = vrjoystick(1);

dt = 1/50;              % ekran/kumanda yenileme hizi (render icin)
dt_ctrl = 1/s.i2cRate;  % MPU6050+STM32F411 icin gercekci sensor/kontrol dongu hizi
dt_dyn  = 0.001;

x = zeros(16,1);
x(13:16) = p.m*p.g/4;
att.phi = 0; att.theta = 0; att.psi = 0; att.gyroBias = zeros(3,1);
sp.x = 0; sp.y = 0; sp.z = 0; sp.phi = 0; sp.theta = 0; sp.psi = 0;
armed = true;

La = p.L/sqrt(2);
armPts_body = [ La, La, 0;  La,-La, 0;  -La,-La, 0;  -La, La, 0]';
spinDir = [1 -1 1 -1];
propRadius = 0.45*La;
theta_c = linspace(0, 2*pi, 24);
circ_body = [propRadius*cos(theta_c); propRadius*sin(theta_c); zeros(1,numel(theta_c))];
motorRadius = 0.16*La;
theta_m = linspace(0, 2*pi, 12);
motor_body = [motorRadius*cos(theta_m); motorRadius*sin(theta_m); -0.03*La*ones(1,numel(theta_m))];
hs = 0.30*La;
body_body = [ hs, hs, 0.01*La;  hs,-hs, 0.01*La;  -hs,-hs, 0.01*La;  -hs, hs, 0.01*La]';
arrowLen = 1.25*La; arrowW = 0.18*La;
frontArrow_body = [arrowLen,0,0.02*La;  arrowLen-0.35*La,arrowW,0.02*La;  arrowLen-0.35*La,-arrowW,0.02*La]';
shadowR = La*1.15;
circ_shadow = [shadowR*cos(theta_c); shadowR*sin(theta_c)];

fig = figure('Name','Quadcopter CANLI Ucus - Kumanda Kontrolu', 'Color',[0.97 0.97 0.99], 'Position',[100 80 980 720]);
ax = axes(fig); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal'); box(ax,'on');
xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); zlabel(ax,'Yukseklik (m)');
view(ax, 40, 22);
try, rotate3d(ax,'on'); catch, end

R0 = 4;
xlim(ax, [-R0 R0]); ylim(ax, [-R0 R0]); zlim(ax, [0 3]);
[gx,gy] = meshgrid(linspace(-R0,R0,14), linspace(-R0,R0,14));
groundSurf = surf(ax, gx, gy, zeros(size(gx)), 'FaceColor',[0.88 0.93 0.88], 'FaceAlpha',0.5, 'EdgeColor',[0.8 0.8 0.8]);

shadowPatch = patch(ax, 'XData',zeros(1,numel(theta_c)), 'YData',zeros(1,numel(theta_c)), ...
    'ZData',zeros(1,numel(theta_c)), 'FaceColor',[0.2 0.2 0.2], 'FaceAlpha',0.25, 'EdgeColor','none');
dropLine = plot3(ax, [0 0],[0 0],[0 0], ':', 'Color',[0.4 0.4 0.4], 'LineWidth',1.2);

armLines = gobjects(4,1);
for i = 1:4
    armLines(i) = plot3(ax, [0 0],[0 0],[0 0], '-', 'LineWidth',6, 'Color',[0.3 0.32 0.35]);
end
bodyPatch = patch(ax, 'XData',zeros(1,4), 'YData',zeros(1,4), 'ZData',zeros(1,4), ...
    'FaceColor',[0.92 0.92 0.95], 'EdgeColor',[0.2 0.2 0.2], 'LineWidth',1.2);
arrowPatch = patch(ax, 'XData',zeros(1,3), 'YData',zeros(1,3), 'ZData',zeros(1,3), ...
    'FaceColor',[0.85 0.1 0.1], 'EdgeColor','none');

propColors  = [0.85 0.15 0.15; 0.85 0.15 0.15; 0.15 0.15 0.2; 0.15 0.15 0.2];
motorPatches = gobjects(4,1); propPatches = gobjects(4,1); bladeLines = gobjects(4,1);
for i = 1:4
    motorPatches(i) = patch(ax, 'XData',zeros(1,numel(theta_m)), 'YData',zeros(1,numel(theta_m)), ...
        'ZData',zeros(1,numel(theta_m)), 'FaceColor',[0.25 0.25 0.28], 'EdgeColor','none');
    propPatches(i) = patch(ax, 'XData',zeros(1,numel(theta_c)), 'YData',zeros(1,numel(theta_c)), ...
        'ZData',zeros(1,numel(theta_c)), 'FaceColor',propColors(i,:), 'EdgeColor',propColors(i,:)*0.7, 'FaceAlpha',0.55);
    bladeLines(i) = plot3(ax, [0 0],[0 0],[0 0], '-', 'LineWidth',1.5, 'Color',[1 1 1]);
end
trailLine = plot3(ax, NaN, NaN, NaN, '-', 'Color',[0.1 0.4 0.9], 'LineWidth',2);

infoBox = annotation(fig, 'textbox', [0.015 0.68 0.30 0.28], 'String','', ...
    'FontSize',13, 'FontWeight','bold', 'FontName','Consolas', ...
    'BackgroundColor',[1 1 1], 'EdgeColor',[0.3 0.3 0.3], 'LineWidth',1, ...
    'VerticalAlignment','top', 'Interpreter','none');
annotation(fig, 'textbox', [0.015 0.02 0.6 0.05], ...
    'String','Throttle ortada=irtifa sabit, yukari=tirman, asagi=in  |  Pencereyi kapatinca ucus biter', ...
    'FontSize',9, 'Color',[0.3 0.3 0.3], 'EdgeColor','none', 'Interpreter','none');

fprintf('=== CANLI UCUS BASLADI (her zaman ARMED) ===\n');
fprintf('Pencereyi kapatarak ya da buton %d ile cikabilirsin.\n\n', QUIT_BUTTON);

trail = nan(600,3);
trailN = 0;
spinAngles = zeros(1,4);

while ishandle(fig)
    loopT0 = tic;

    [axv, btn] = read(j);
    if numel(btn) >= QUIT_BUTTON && btn(QUIT_BUTTON), break; end

    armed = true;  % her zaman armed - kullanici istegi uzerine arm/disarm kaldirildi

    rollIn  = SIGN_ROLL  * axv(AXIS_ROLL);
    pitchIn = SIGN_PITCH * axv(AXIS_PITCH);
    thrIn   = SIGN_THROTTLE * axv(AXIS_THROTTLE);
    yawIn   = SIGN_YAW   * axv(AXIS_YAW);
    if abs(rollIn)  < DEADZONE, rollIn  = 0; end
    if abs(pitchIn) < DEADZONE, pitchIn = 0; end
    if abs(thrIn)   < DEADZONE, thrIn   = 0; end
    if abs(yawIn)   < DEADZONE, yawIn   = 0; end

    sp.phi   = rollIn  * maxTilt;
    sp.theta = pitchIn * maxTilt;
    sp.psi   = sp.psi + yawIn*maxYawRate*dt;

    if armed
        sp.z = sp.z + thrIn*maxClimbRate*dt;
        sp.z = max(sp.z, 0);

        % Bir render karesi (dt) icinde, MPU6050/STM32F411'in gercekci
        % dongu hizinda (dt_ctrl) birden fazla kontrolcu+tahmin adimi kosar.
        nCtrl = max(1, round(dt/dt_ctrl));
        dtSub = dt/nCtrl;
        nsub  = max(1, round(dtSub/dt_dyn));
        for c = 1:nCtrl
            [Fcmd, gains, att] = quad_controller_real(att, x, sp, gains, dtSub, p, s);
            for k = 1:nsub
                k1 = quad_deriv(x,               Fcmd, p);
                k2 = quad_deriv(x + dt_dyn/2*k1, Fcmd, p);
                k3 = quad_deriv(x + dt_dyn/2*k2, Fcmd, p);
                k4 = quad_deriv(x + dt_dyn*k3,   Fcmd, p);
                x  = x + dt_dyn/6*(k1 + 2*k2 + 2*k3 + k4);
            end
        end
        if x(3) < 0
            x(3) = 0; x(6) = max(x(6),0);
        end
    else
        sp.z = x(3);
        x(13:16) = 0;
    end

    pos = x(1:3)'; phi = x(7); theta = x(8); psi = x(9);
    cphi=cos(phi); sphi=sin(phi); cth=cos(theta); sth=sin(theta); cpsi=cos(psi); spsi=sin(psi);
    Rm = [cpsi*cth, cpsi*sth*sphi-spsi*cphi, cpsi*sth*cphi+spsi*sphi;
          spsi*cth, spsi*sth*sphi+cpsi*cphi, spsi*sth*cphi-cpsi*sphi;
          -sth,      cth*sphi,                cth*cphi];

    armsWorld = Rm*armPts_body + pos';
    bodyWorld = Rm*body_body + pos';
    arrowWorld = Rm*frontArrow_body + pos';
    set(bodyPatch, 'XData',bodyWorld(1,:), 'YData',bodyWorld(2,:), 'ZData',bodyWorld(3,:));
    set(arrowPatch,'XData',arrowWorld(1,:),'YData',arrowWorld(2,:),'ZData',arrowWorld(3,:));

    spinAngles = spinAngles + spinDir*8*dt*(armed*3+1);
    for i = 1:4
        set(armLines(i), 'XData',[pos(1) armsWorld(1,i)], 'YData',[pos(2) armsWorld(2,i)], 'ZData',[pos(3) armsWorld(3,i)]);
        motorWorld = Rm*motor_body + armsWorld(:,i);
        set(motorPatches(i), 'XData',motorWorld(1,:), 'YData',motorWorld(2,:), 'ZData',motorWorld(3,:));
        propWorld = Rm*circ_body + armsWorld(:,i);
        set(propPatches(i), 'XData',propWorld(1,:), 'YData',propWorld(2,:), 'ZData',propWorld(3,:));
        ca = cos(spinAngles(i)); sa = sin(spinAngles(i));
        blade_body = [propRadius*ca, -propRadius*ca; propRadius*sa, -propRadius*sa; 0 0];
        bladeWorld = Rm*blade_body + armsWorld(:,i);
        set(bladeLines(i), 'XData',bladeWorld(1,:), 'YData',bladeWorld(2,:), 'ZData',bladeWorld(3,:));
    end

    trailN = trailN + 1;
    trail(mod(trailN-1,size(trail,1))+1, :) = pos;
    validTrail = trail(~isnan(trail(:,1)),:);
    set(trailLine, 'XData',validTrail(:,1), 'YData',validTrail(:,2), 'ZData',validTrail(:,3));

    shadowWorld = circ_shadow + pos(1:2)';
    set(shadowPatch, 'XData',shadowWorld(1,:), 'YData',shadowWorld(2,:), 'ZData',zeros(1,numel(theta_c)));
    set(dropLine, 'XData',[pos(1) pos(1)], 'YData',[pos(2) pos(2)], 'ZData',[0 pos(3)]);

    if pos(1) < xlim(ax)*[1;0]+0.5 || pos(1) > xlim(ax)*[0;1]-0.5 || ...
       pos(2) < ylim(ax)*[1;0]+0.5 || pos(2) > ylim(ax)*[0;1]-0.5
        xlim(ax, [pos(1)-R0 pos(1)+R0]); ylim(ax, [pos(2)-R0 pos(2)+R0]);
        [gx,gy] = meshgrid(linspace(pos(1)-R0,pos(1)+R0,14), linspace(pos(2)-R0,pos(2)+R0,14));
        set(groundSurf, 'XData',gx, 'YData',gy, 'ZData',zeros(size(gx)));
    end
    if pos(3) > zlim(ax)*[0;1]-0.5
        zlim(ax, [0 pos(3)+2]);
    end

    statusTxt = 'DISARMED';
    if armed, statusTxt = 'ARMED'; end
    infoTxt = sprintf(['Durum     : %s\n' ...
                        'Yukseklik : %5.2f m\n' ...
                        '          : Gercek   MPU6050\n' ...
                        'Roll      : %6.1f   %6.1f\n' ...
                        'Pitch     : %6.1f   %6.1f\n' ...
                        'Yaw       : %6.1f   %6.1f\n' ...
                        '\n' ...
                        'Throttle  : %5.2f\n' ...
                        'Roll in   : %5.2f\n' ...
                        'Pitch in  : %5.2f\n' ...
                        'Yaw in    : %5.2f'], ...
        statusTxt, pos(3), ...
        rad2deg(phi), rad2deg(att.phi), rad2deg(theta), rad2deg(att.theta), rad2deg(psi), rad2deg(att.psi), ...
        thrIn, rollIn, pitchIn, yawIn);
    set(infoBox, 'String', infoTxt);

    drawnow limitrate;

    elapsed = toc(loopT0);
    if elapsed < dt, pause(dt-elapsed); end
end

try, close(j); catch, end
fprintf('Ucus bitti.\n');
end
