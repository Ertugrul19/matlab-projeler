function animate_quad(log, p, speedMult)
% 3D quadcopter animasyonu. run_quad_pid_test calistiktan sonra kullan:
%   run_quad_pid_test
%   animate_quad(log, p)
% Daha hizli oynatmak icin: animate_quad(log, p, 2)  (2x hiz)
if nargin < 3, speedMult = 1; end

if any(~isfinite(log.x(:)))
    error(['Simulasyon verisi NaN/Inf iceriyor (kararsiz simulasyon) - animasyon guvenli degil.\n' ...
           'run_quad_pid_test calistirdiginda cikan uyariyi kontrol et; quad_params.m ve init_gains.m ' ...
           'degerlerini gozden gecir, sonra tekrar dene.']);
end

fps = 30;
dt_log = log.t(2) - log.t(1);
skip = max(1, round((1/fps)/dt_log/speedMult));
idxs = 1:skip:length(log.t);
frameDt = skip*dt_log;

La = p.L/sqrt(2);
% Motor kollari (govde eksen takimi, X konfigurasyonu - quad_deriv.m ile ayni)
armPts_body = [ La, La, 0;    % M1 on-sol
                La,-La, 0;    % M2 on-sag
               -La,-La, 0;    % M3 arka-sag
               -La, La, 0]';  % M4 arka-sol  (3x4)
spinDir = [1 -1 1 -1];        % kosegen motorlar ayni yonde doner (gercek fizige uygun)

propRadius = 0.45*La;
theta_c = linspace(0, 2*pi, 24);
circ_body = [propRadius*cos(theta_c); propRadius*sin(theta_c); zeros(1,numel(theta_c))];
motorRadius = 0.16*La;
theta_m = linspace(0, 2*pi, 12);
motor_body = [motorRadius*cos(theta_m); motorRadius*sin(theta_m); -0.03*La*ones(1,numel(theta_m))];

hs = 0.30*La;   % govde plakasi yari-genisligi
body_body = [ hs,  hs, 0.01*La;  hs, -hs, 0.01*La; -hs, -hs, 0.01*La; -hs, hs, 0.01*La]';

arrowLen = 1.25*La; arrowW = 0.18*La;
frontArrow_body = [arrowLen,0,0.02*La;  arrowLen-0.35*La,arrowW,0.02*La;  arrowLen-0.35*La,-arrowW,0.02*La]';

shadowR = La*1.15;
circ_shadow = [shadowR*cos(theta_c); shadowR*sin(theta_c)];

traj = log.x(:,1:3);

fig = figure('Name','Quadcopter 3D Simulasyon','Color',[0.97 0.97 0.99], 'Position',[100 80 980 720]);
ax = axes(fig); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal'); box(ax,'on');
xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); zlabel(ax,'Yukseklik (m)');
view(ax, 40, 22);
try, rotate3d(ax,'on'); catch, end

marg = max(0.6, 2*La);
xlim(ax, [min(traj(:,1))-marg, max(traj(:,1))+marg]);
ylim(ax, [min(traj(:,2))-marg, max(traj(:,2))+marg]);
zlim(ax, [0, max(traj(:,3))+marg]);

xr = xlim(ax); yr = ylim(ax);
[gx,gy] = meshgrid(linspace(xr(1),xr(2),14), linspace(yr(1),yr(2),14));
surf(ax, gx, gy, zeros(size(gx)), 'FaceColor',[0.88 0.93 0.88], ...
    'FaceAlpha',0.5, 'EdgeColor',[0.8 0.8 0.8]);

plot3(ax, traj(:,1), traj(:,2), traj(:,3), '--', 'Color',[0.65 0.65 0.9], 'LineWidth',1);

% --- Golge (yerdeki konum) ve dusey ip ---
shadowPatch = patch(ax, 'XData',zeros(1,numel(theta_c)), 'YData',zeros(1,numel(theta_c)), ...
    'ZData',zeros(1,numel(theta_c)), 'FaceColor',[0.2 0.2 0.2], 'FaceAlpha',0.25, 'EdgeColor','none');
dropLine = plot3(ax, [0 0],[0 0],[0 0], ':', 'Color',[0.4 0.4 0.4], 'LineWidth',1.2);

% --- Kollar (kalin, govde renginde) ---
armLines = gobjects(4,1);
for i = 1:4
    armLines(i) = plot3(ax, [0 0],[0 0],[0 0], '-', 'LineWidth',6, 'Color',[0.3 0.32 0.35]);
end

% --- Govde plakasi (merkez hub) ---
bodyPatch = patch(ax, 'XData',zeros(1,4), 'YData',zeros(1,4), 'ZData',zeros(1,4), ...
    'FaceColor',[0.92 0.92 0.95], 'EdgeColor',[0.2 0.2 0.2], 'LineWidth',1.2);

% --- On yon oku (kirmizi ucgen) ---
arrowPatch = patch(ax, 'XData',zeros(1,3), 'YData',zeros(1,3), 'ZData',zeros(1,3), ...
    'FaceColor',[0.85 0.1 0.1], 'EdgeColor','none');

% --- Motor govdeleri + pervaneler ---
propColors  = [0.85 0.15 0.15; 0.85 0.15 0.15; 0.15 0.15 0.2; 0.15 0.15 0.2]; % on: kirmizi, arka: koyu
motorPatches = gobjects(4,1);
propPatches  = gobjects(4,1);
bladeLines   = gobjects(4,1);
for i = 1:4
    motorPatches(i) = patch(ax, 'XData',zeros(1,numel(theta_m)), 'YData',zeros(1,numel(theta_m)), ...
        'ZData',zeros(1,numel(theta_m)), 'FaceColor',[0.25 0.25 0.28], 'EdgeColor','none');
    propPatches(i) = patch(ax, 'XData',zeros(1,numel(theta_c)), 'YData',zeros(1,numel(theta_c)), ...
        'ZData',zeros(1,numel(theta_c)), 'FaceColor',propColors(i,:), 'EdgeColor',propColors(i,:)*0.7, 'FaceAlpha',0.55);
    bladeLines(i) = plot3(ax, [0 0],[0 0],[0 0], '-', 'LineWidth',1.5, 'Color',[1 1 1]);
end

trailLine  = plot3(ax, NaN, NaN, NaN, '-', 'Color',[0.1 0.4 0.9], 'LineWidth',2);

% --- Bilgi paneli (herkesin okuyabilecegi buyuk yazi) ---
infoBox = annotation(fig, 'textbox', [0.015 0.70 0.30 0.26], 'String','', ...
    'FontSize',13, 'FontWeight','bold', 'FontName','Consolas', ...
    'BackgroundColor',[1 1 1], 'EdgeColor',[0.3 0.3 0.3], 'LineWidth',1, ...
    'VerticalAlignment','top', 'Interpreter','none');

annotation(fig, 'textbox', [0.015 0.02 0.5 0.05], ...
    'String','Kirmizi pervaneler = dronun ONU   |   Gri golge = yerdeki konum   |   Mavi iz = izlenen yol', ...
    'FontSize',9, 'Color',[0.3 0.3 0.3], 'EdgeColor','none', 'Interpreter','none');

spinAngles = zeros(1,4);

for k = idxs
    pos = log.x(k,1:3);
    vel = log.x(k,4:6);
    phi = log.x(k,7); theta = log.x(k,8); psi = log.x(k,9);

    cphi=cos(phi); sphi=sin(phi);
    cth=cos(theta); sth=sin(theta);
    cpsi=cos(psi); spsi=sin(psi);
    R = [cpsi*cth, cpsi*sth*sphi-spsi*cphi, cpsi*sth*cphi+spsi*sphi;
         spsi*cth, spsi*sth*sphi+cpsi*cphi, spsi*sth*cphi-cpsi*sphi;
         -sth,      cth*sphi,                cth*cphi];

    armsWorld  = R*armPts_body + pos';
    bodyWorld  = R*body_body + pos';
    arrowWorld = R*frontArrow_body + pos';

    set(bodyPatch, 'XData',bodyWorld(1,:), 'YData',bodyWorld(2,:), 'ZData',bodyWorld(3,:));
    set(arrowPatch,'XData',arrowWorld(1,:),'YData',arrowWorld(2,:),'ZData',arrowWorld(3,:));

    spinAngles = spinAngles + spinDir*8*frameDt;  % gorsel donme efekti

    for i = 1:4
        set(armLines(i), 'XData',[pos(1) armsWorld(1,i)], 'YData',[pos(2) armsWorld(2,i)], 'ZData',[pos(3) armsWorld(3,i)]);

        motorWorld = R*motor_body + armsWorld(:,i);
        set(motorPatches(i), 'XData',motorWorld(1,:), 'YData',motorWorld(2,:), 'ZData',motorWorld(3,:));

        propWorld = R*circ_body + armsWorld(:,i);
        set(propPatches(i), 'XData',propWorld(1,:), 'YData',propWorld(2,:), 'ZData',propWorld(3,:));

        ca = cos(spinAngles(i)); sa = sin(spinAngles(i));
        blade_body = [propRadius*ca, -propRadius*ca; propRadius*sa, -propRadius*sa; 0 0];
        bladeWorld = R*blade_body + armsWorld(:,i);
        set(bladeLines(i), 'XData',bladeWorld(1,:), 'YData',bladeWorld(2,:), 'ZData',bladeWorld(3,:));
    end

    set(trailLine, 'XData',traj(1:k,1), 'YData',traj(1:k,2), 'ZData',traj(1:k,3));

    shadowWorld = circ_shadow + pos(1:2)';
    set(shadowPatch, 'XData',shadowWorld(1,:), 'YData',shadowWorld(2,:), 'ZData',zeros(1,numel(theta_c)));
    set(dropLine, 'XData',[pos(1) pos(1)], 'YData',[pos(2) pos(2)], 'ZData',[0 pos(3)]);

    hSpeed = norm(vel(1:2));
    infoTxt = sprintf(['Zaman     : %5.2f s\n' ...
                        'Yukseklik : %5.2f m\n' ...
                        'Yatay Hiz : %5.2f m/s\n' ...
                        'Dusey Hiz : %5.2f m/s\n' ...
                        '\n' ...
                        'Roll (yatis)  : %6.1f\n' ...
                        'Pitch (egilme): %6.1f\n' ...
                        'Yaw (donus)   : %6.1f'], ...
        log.t(k), pos(3), hSpeed, vel(3), rad2deg(phi), rad2deg(theta), rad2deg(psi));
    set(infoBox, 'String', infoTxt);

    drawnow;
end
end
