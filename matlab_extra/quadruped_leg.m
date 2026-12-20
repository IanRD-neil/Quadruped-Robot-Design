%% quadruped_leg.m
% Quadruped Walking Robot - one leg in MATLAB (Introduction to Robotics, NTUST, Fall 2026)
% Same model as quadruped.py (design v2), written again in plain MATLAB (no toolbox)
% to check that the Python results do not depend on the language.
%   Ch. 3  frames, modified DH, forward kinematics
%   Ch. 4  inverse kinematics (two branches, we use knee back)
%   Ch. 5  Jacobian, singularity, tau = J^T F, velocity ellipses
%   Ch. 6  dynamics: closed form vs iterative Newton-Euler, swing torques,
%          Cartesian dynamics (effective mass) and an energy check
% Run it with F5. The figures are saved as PNG in the figures/ folder next to this file.
clear; clc; close all;
here = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~exist(here, 'dir'), mkdir(here); end

%% 0. Parameters of design v2 (same numbers as quadruped.py)
g = 9.81;
l1 = 0.085;  l2 = 0.050;            % thigh and shank [m]
m_servo = 0.0134;                   % MG90S at 6 V [kg]
rho1 = 0.12; rho2 = 0.08;           % PLA thigh / shank, mass per length [kg/m]
m_foot = 0.003;                     % rubber foot
J_rotor = 1e-4;                     % reflected rotor inertia of the servo (estimate) [kg m^2]
S = 0.070; T_sw = 0.30;             % stride [m] and swing time [s]
body_h = 0.100; step_h = 0.025;     % hip height and step height [m]

% mass properties of the links (Lesson 7): knee servo on the thigh, rubber foot on the shank
m1  = rho1*l1 + m_servo;
lc1 = (rho1*l1*l1/2 + m_servo*l1)/m1;
I1  = rho1*l1*l1^2/12 + rho1*l1*(l1/2 - lc1)^2 + m_servo*(l1 - lc1)^2;
m2  = rho2*l2 + m_foot;
lc2 = (rho2*l2*l2/2 + m_foot*l2)/m2;
I2  = rho2*l2*l2^2/12 + rho2*l2*(l2/2 - lc2)^2 + m_foot*(l2 - lc2)^2;
P = struct('l1',l1,'l2',l2,'m1',m1,'lc1',lc1,'I1',I1,'m2',m2,'lc2',lc2,'I2',I2,'g',g);
m_total = 0.160 + 0.050 + 4*m_servo + 4*(m1 + m2);   % core + payload + hip servos + 4 legs

fprintf('=== Quadruped leg in MATLAB (design v2) ===\n');
fprintf('thigh: m1 = %.1f g, lc1 = %.1f mm, Izz about the hip = %.3e kg m^2\n', ...
        m1*1e3, lc1*1e3, I1 + m1*lc1^2);
fprintf('shank: m2 = %.1f g, lc2 = %.1f mm\n', m2*1e3, lc2*1e3);
fprintf('total robot mass = %.0f g\n\n', m_total*1e3);

%% 1. Chapter 3: frames and forward kinematics (modified DH)
% frame {0} at the hip: x0 points down, y0 points back, z0 = hip axis
% DH table: row 1 (a0 = 0, alpha0 = 0, d1 = 0, theta1 = q1), row 2 (a1 = l1, 0, 0, q2), tool Tx(l2)
rng(1);
err_fk = 0; err_R = 0;
for k = 1:500
    q = [deg2rad(-60) + rand*deg2rad(180), -rand*deg2rad(150)];
    T = mdh(0,0,0,q(1)) * mdh(l1,0,0,q(2)) * transl_x(l2);
    p_dh = T(1:2,4);
    p_geo = [l1*cos(q(1)) + l2*cos(q(1)+q(2)); l1*sin(q(1)) + l2*sin(q(1)+q(2))];
    err_fk = max(err_fk, max(abs(p_dh - p_geo)));
    R = T(1:3,1:3);
    err_R = max(err_R, max(max(abs(R'*R - eye(3)))));
end
fprintf('1) FK, DH chain vs direct geometry, 500 random poses: max error = %.1e m\n', err_fk);
fprintf('   R^T R = I for every rotation: max error = %.1e\n\n', err_R);

%% 2. Chapter 4: inverse kinematics
[q1s, q2s] = ik_leg(0, -body_h, l1, l2, -1);          % standing pose, knee back
[q1f, q2f] = ik_leg(0, -body_h, l1, l2, +1);          % other branch (knee front)
fprintf('2) IK for the standing pose (foot 100 mm under the hip)\n');
fprintf('   knee back : q1 = %6.2f deg, q2 = %7.2f deg  <- the one we use\n', rad2deg(q1s), rad2deg(q2s));
fprintf('   knee front: q1 = %6.2f deg, q2 = %7.2f deg  (servo can not bend this way)\n', rad2deg(q1f), rad2deg(q2f));

% swing path of the foot (Ch. 7): quintic in x, lift 64 s^3 (1-s)^3 in z
dt = 1e-3;
t = (0:dt:T_sw - dt/2)';
s = t/T_sw;
h  = 10*s.^3 - 15*s.^4 + 6*s.^5;
h1 = 30*s.^2 - 60*s.^3 + 30*s.^4;
h2 = 60*s - 180*s.^2 + 120*s.^3;
b  = 64*s.^3.*(1-s).^3;
b1 = 192*s.^2.*(1-s).^2.*(1-2*s);
b2 = 384*s.*(1-s).*(1 - 5*s + 5*s.^2);
x  = -S/2 + S*h;    xd = S*h1/T_sw;       xdd = S*h2/T_sw^2;
z  = -body_h + step_h*b;  zd = step_h*b1/T_sw;  zdd = step_h*b2/T_sw^2;
[q1, q2] = ik_leg(x, z, l1, l2, -1);
[xb, zb] = foot_rel(q1, q2, l1, l2);
fprintf('   FK(IK(p)) = p over the swing path (%d points): max error = %.1e m\n\n', ...
        numel(t), max(abs([xb - x; zb - z])));

%% 3. Chapter 5: Jacobian, singularity and tau = J^T F
q = [0.5, -1.4];
J = jac(q, l1, l2);
hh = 1e-6; Jfd = zeros(2);
for i = 1:2
    e = zeros(1,2); e(i) = hh;
    [xp, zp] = foot_rel(q(1)+e(1), q(2)+e(2), l1, l2);
    [xm, zm] = foot_rel(q(1)-e(1), q(2)-e(2), l1, l2);
    Jfd(:,i) = [xp - xm; zp - zm]/(2*hh);
end
fprintf('3) Jacobian at q = (0.5, -1.4) rad: max |J - finite differences| = %.1e\n', max(abs(J(:) - Jfd(:))));
fprintf('   det J = %.6f,  -l1 l2 sin(q2) = %.6f  -> singular when the knee is straight\n', ...
        det(J), -l1*l2*sin(q(2)));
F = [0; m_total*g/4];                                  % floor force on one foot, standing on 4
[q1t, q2t] = ik_leg(0, -0.133, l1, l2, -1);            % almost straight leg (body 133 mm)
poses = [q1s q2s; q1t q2t];
names = {'standing (100 mm)', 'almost straight (133 mm)'};
tau_knee = zeros(2,1); sig_min = zeros(2,1);
for k = 1:2
    Jk = jac(poses(k,:), l1, l2);
    sv = svd(Jk);
    tau = -Jk'*F;
    tau_knee(k) = abs(tau(2)); sig_min(k) = sv(end);
    fprintf('   %-26s q2 = %6.1f deg, sigma_min = %.4f, knee torque = %.4f N m\n', ...
            names{k}, rad2deg(poses(k,2)), sv(end), abs(tau(2)));
end
fprintf('   -> straight leg: less knee torque, but the foot can hardly move up/down (rule R2: |q2| >= 20 deg)\n\n');

%% 4. Chapter 6: closed form vs iterative Newton-Euler (300 random states)
err_ne = 0;
for k = 1:300
    q   = [deg2rad(-60) + rand*deg2rad(180), -rand*deg2rad(150)];
    qd  = 8*randn(1,2);  qdd = 200*randn(1,2);
    tau_cf = leg_M(q,P)*qdd' + leg_C(q,qd,P) + leg_G(q,P);
    tau_ne = newton_euler(q, qd, qdd, P);
    err_ne = max(err_ne, max(abs(tau_cf - tau_ne)));
end
Ms = leg_M([q1s q2s], P);
fprintf('4) dynamics M qdd + C qd + g: Newton-Euler vs closed form, max error = %.1e N m\n', err_ne);
fprintf('   M at the standing pose is symmetric and positive definite, eigenvalues = [%.3e %.3e]\n\n', eig(Ms));

%% 5. Swing torques of one leg (inverse dynamics + servo rotor)
n = numel(t);
qv = [q1 q2]; qdv = zeros(n,2); qddv = zeros(n,2);
Tin = zeros(n,2); Tco = zeros(n,2); Tgr = zeros(n,2); Tro = zeros(n,2);
for k = 1:n
    qk = qv(k,:);
    Jk = jac(qk, l1, l2);
    qdk = (Jk \ [xd(k); zd(k)])';                      % qdot = J^-1 pdot
    w1 = qdk(1); w12 = qdk(1) + qdk(2);
    s1 = sin(qk(1)); c1 = cos(qk(1)); s12 = sin(qk(1)+qk(2)); c12 = cos(qk(1)+qk(2));
    Jd = [l1*s1*w1 + l2*s12*w12, l2*s12*w12; l1*c1*w1 + l2*c12*w12, l2*c12*w12];
    qddk = (Jk \ ([xdd(k); zdd(k)] - Jd*qdk'))';       % qddot = J^-1 (pddot - Jdot qdot)
    qdv(k,:) = qdk; qddv(k,:) = qddk;
    Tin(k,:) = (leg_M(qk,P)*qddk')';
    Tco(k,:) = leg_C(qk,qdk,P)';
    Tgr(k,:) = leg_G(qk,P)';
    Tro(k,:) = J_rotor*qddk;
end
Ttot = Tin + Tco + Tgr + Tro;
pk = @(A) max(abs(A))*1e3;
fprintf('5) swing of one leg (%.2f s), peak |torque| [mN m]     hip    knee\n', T_sw);
fprintf('   M(q) qdd                                    %6.1f  %6.1f\n', pk(Tin));
fprintf('   C(q, qd) qd                                 %6.1f  %6.1f\n', pk(Tco));
fprintf('   g(q)                                        %6.1f  %6.1f\n', pk(Tgr));
fprintf('   servo rotor J_r qdd                         %6.1f  %6.1f\n', pk(Tro));
fprintf('   total                                       %6.1f  %6.1f\n\n', pk(Ttot));

%% 6. Cartesian dynamics: effective mass at the foot, M_x = J^-T (M + J_r) J^-1
q2list = deg2rad([-88 -20 -3]);
Mx_max = zeros(size(q2list));
fprintf('6) effective mass at the foot (q1 = 30 deg)\n');
for k = 1:numel(q2list)
    qk = [deg2rad(30) q2list(k)];
    Ji = inv(jac(qk, l1, l2));
    ev = eig(Ji'*(leg_M(qk,P) + J_rotor*eye(2))*Ji);
    Mx_max(k) = max(ev);
    fprintf('   q2 = %4.0f deg: %8.0f .. %8.0f g\n', rad2deg(q2list(k)), min(ev)*1e3, max(ev)*1e3);
end
fprintf('   -> it blows up near the singularity, another reason for the knee rule\n\n');

%% 7. Energy check: the leg falls with the servos off (RK4, no friction)
Msv = @(q) leg_M(q,P) + J_rotor*eye(2);
f = @(xs) [xs(3:4); Msv(xs(1:2)') \ (-leg_C(xs(1:2)', xs(3:4)', P) - leg_G(xs(1:2)', P))];
U = @(q) -g*(m1*lc1*cos(q(1)) + m2*(l1*cos(q(1)) + lc2*cos(q(1)+q(2))));
E = @(xs) 0.5*xs(3:4)'*Msv(xs(1:2)')*xs(3:4) + U(xs(1:2)');
xs = [deg2rad(30); deg2rad(-88); 0; 0];
h_rk = 1e-4; E0 = E(xs); drift = 0;
for k = 1:round(1/h_rk)
    k1 = f(xs); k2 = f(xs + h_rk/2*k1); k3 = f(xs + h_rk/2*k2); k4 = f(xs + h_rk*k3);
    xs = xs + h_rk/6*(k1 + 2*k2 + 2*k3 + k4);
    drift = max(drift, abs(E(xs) - E0));
end
fprintf('7) leg falling for 1 s with no friction: energy drift = %.1e J (start %.2f mJ)\n\n', drift, E0*1e3);

%% 8. Comparison with the Python scripts of the repo
fprintf('=== MATLAB vs Python (results/*.json) ===\n');
cmp = {'standing knee torque [N m]',        tau_knee(1),  0.040212;
       'straight-leg knee torque [N m]',    tau_knee(2),  0.010572;
       'sigma_min standing',                sig_min(1),   0.040809;
       'sigma_min straight',                sig_min(2),   0.010482;
       'swing peak hip [mN m]',             pk(Ttot)*[1;0], 20.666;
       'swing peak knee [mN m]',            pk(Ttot)*[0;1], 17.973;
       'effective mass, q2 = -88 deg [g]',  Mx_max(1)*1e3, 74.027};
for k = 1:size(cmp,1)
    fprintf('   %-34s MATLAB %9.4f   Python %9.4f\n', cmp{k,1}, cmp{k,2}, cmp{k,3});
end

%% Figures
% (a) leg poses along the swing
fig1 = figure('Name','Leg and swing path','Color','w');
try, theme(fig1, 'light'); catch, end   % MATLAB R2025a+ uses a dark theme by default
hold on; axis equal; grid on;
plot(x*1e3, z*1e3, 'k--', 'LineWidth', 1.2);
for k = round(linspace(1, n, 7))
    [xk, zk] = knee_rel(q1(k), l1);
    plot([0 xk x(k)]*1e3, [0 zk z(k)]*1e3, '-o', 'LineWidth', 2, 'MarkerSize', 4);
end
[xk, zk] = knee_rel(q1s, l1);
plot([0 xk 0]*1e3, [0 zk -body_h]*1e3, 'k-o', 'LineWidth', 3);
xlabel('x forward [mm]'); ylabel('z up [mm]');
title('One leg: standing pose (black) and the swing (IK, Ch. 4)');
exportgraphics(fig1, fullfile(here, 'fig_leg_swing.png'), 'Resolution', 150);

% (b) swing torques
fig2 = figure('Name','Swing torques','Color','w');
try, theme(fig2, 'light'); catch, end   % MATLAB R2025a+ uses a dark theme by default
lbl = {'hip','knee'};
for j = 1:2
    subplot(1,2,j); hold on; grid on;
    plot(t, Tin(:,j)*1e3, 'LineWidth', 1.5);
    plot(t, Tco(:,j)*1e3, 'LineWidth', 1.5);
    plot(t, Tgr(:,j)*1e3, 'LineWidth', 1.5);
    plot(t, Tro(:,j)*1e3, 'LineWidth', 1.5);
    plot(t, Ttot(:,j)*1e3, 'k', 'LineWidth', 2.5);
    xlabel('t [s]'); ylabel('torque [mN m]'); title(['Swing torque, ' lbl{j}]);
    if j == 1, legend('M qdd','C qd','g(q)','rotor','total','Location','best'); end
end
exportgraphics(fig2, fullfile(here, 'fig_swing_torques.png'), 'Resolution', 150);

% (c) velocity ellipses: standing vs almost straight
fig3 = figure('Name','Velocity ellipses','Color','w');
try, theme(fig3, 'light'); catch, end   % MATLAB R2025a+ uses a dark theme by default
hold on; axis equal; grid on;
th = linspace(0, 2*pi, 200); circ = [cos(th); sin(th)];
col = {[0 0.45 0.74], [0.85 0.2 0.2]};
for k = 1:2
    v = jac(poses(k,:), l1, l2)*circ;
    plot(v(1,:), v(2,:), 'Color', col{k}, 'LineWidth', 2);
end
legend(names, 'Location', 'best');
xlabel('v_x [m/s]'); ylabel('v_z [m/s]');
title('Velocity ellipse v = J qdot, |qdot| = 1 rad/s (Ch. 5)');
exportgraphics(fig3, fullfile(here, 'fig_velocity_ellipses.png'), 'Resolution', 150);
fprintf('\nFigures saved in %s\n', here);

%% ---------------- local functions ----------------
function T = mdh(a, alpha, d, theta)
% modified DH block (Craig): Rx(alpha) Tx(a) Rz(theta) Tz(d)
ca = cos(alpha); sa = sin(alpha); ct = cos(theta); st = sin(theta);
T = [ct, -st, 0, a;
     st*ca, ct*ca, -sa, -sa*d;
     st*sa, ct*sa, ca, ca*d;
     0 0 0 1];
end

function T = transl_x(a)
T = eye(4); T(1,4) = a;
end

function [x, z] = foot_rel(q1, q2, l1, l2)
% foot relative to the hip, x forward, z up
x = -(l1*sin(q1) + l2*sin(q1 + q2));
z = -(l1*cos(q1) + l2*cos(q1 + q2));
end

function [x, z] = knee_rel(q1, l1)
x = -l1*sin(q1); z = -l1*cos(q1);
end

function [q1, q2] = ik_leg(x, z, l1, l2, branch)
% analytical IK (Craig 4.4). In frame {0}: x0 = -z, y0 = -x. branch = -1 -> knee back
x0 = -z; y0 = -x;
c2 = (x0.^2 + y0.^2 - l1^2 - l2^2)/(2*l1*l2);
c2 = min(max(c2, -1), 1);
s2 = branch*sqrt(1 - c2.^2);
q2 = atan2(s2, c2);
q1 = atan2(y0, x0) - atan2(l2*s2, l1 + l2*c2);
end

function J = jac(q, l1, l2)
% J = d(x, z)/d(q1, q2), det J = -l1 l2 sin(q2)
s1 = sin(q(1)); c1 = cos(q(1)); s12 = sin(q(1)+q(2)); c12 = cos(q(1)+q(2));
J = [-(l1*c1 + l2*c12), -l2*c12;
      l1*s1 + l2*s12,    l2*s12];
end

function M = leg_M(q, P)
c2 = cos(q(2));
M11 = P.I1 + P.m1*P.lc1^2 + P.I2 + P.m2*(P.l1^2 + P.lc2^2 + 2*P.l1*P.lc2*c2);
M12 = P.I2 + P.m2*(P.lc2^2 + P.l1*P.lc2*c2);
M22 = P.I2 + P.m2*P.lc2^2;
M = [M11 M12; M12 M22];
end

function c = leg_C(q, qd, P)
h = P.m2*P.l1*P.lc2*sin(q(2));
c = [-h*(2*qd(1)*qd(2) + qd(2)^2); h*qd(1)^2];
end

function gv = leg_G(q, P)
% gravity points along +x0 (down), so q = 0 is the leg hanging
s1 = sin(q(1)); s12 = sin(q(1) + q(2));
gv = P.g*[P.m1*P.lc1*s1 + P.m2*(P.l1*s1 + P.lc2*s12); P.m2*P.lc2*s12];
end

function tau = newton_euler(q, qd, qdd, P)
% iterative Newton-Euler (Craig 6.5). Gravity with the trick vd_0 = -g, g = [g 0 0] in {0}
Z = [0;0;1];
Ts = {mdh(0,0,0,q(1)), mdh(P.l1,0,0,q(2)), transl_x(P.l2)};
Pc = {[P.lc1;0;0], [P.lc2;0;0]};
m = [P.m1, P.m2];
Ic = {diag([1e-9 P.I1 P.I1]), diag([1e-9 P.I2 P.I2])};
w = zeros(3,1); wd = zeros(3,1); vd = -[P.g;0;0];
Fo = cell(1,2); No = cell(1,2);
for i = 1:2                                    % outward
    R = Ts{i}(1:3,1:3); Pi = Ts{i}(1:3,4); Ri = R';
    w_n  = Ri*w + qd(i)*Z;
    wd_n = Ri*wd + cross(Ri*w, qd(i)*Z) + qdd(i)*Z;
    vd_n = Ri*(cross(wd, Pi) + cross(w, cross(w, Pi)) + vd);
    w = w_n; wd = wd_n; vd = vd_n;
    vdc = cross(wd, Pc{i}) + cross(w, cross(w, Pc{i})) + vd;
    Fo{i} = m(i)*vdc;
    No{i} = Ic{i}*wd + cross(w, Ic{i}*w);
end
f = zeros(3,1); nn = zeros(3,1); tau = zeros(2,1);
for i = 2:-1:1                                 % inward
    R = Ts{i+1}(1:3,1:3); Pn = Ts{i+1}(1:3,4);
    fi = R*f + Fo{i};
    ni = No{i} + R*nn + cross(Pc{i}, Fo{i}) + cross(Pn, R*f);
    tau(i) = ni'*Z;
    f = fi; nn = ni;
end
end
