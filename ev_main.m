clear; clc; close all;
Paramaters;                       % parameter file

tf   = 60;
SOC0 = 0.8;
Xa_fun = @(t) double(t >= 0);

wc  = 2*pi/(20*Ts);
Kpd = wc*Ld;  Kid = wc*R;
Kpq = wc*Lq;  Kiq = wc*R;
tau_inv = 1.5*Ts;

names = {'Tmax','p','lam_m','R','Ld','Lq','eta_i','Gr','rw','eta','m','m_eq','b_eq','Cd','Af','rho','gravity','c0','k','R0','R1','C1','Qb','kv','V0','al0','vw0','Kpd','Kid','Kpq','Kiq','tau_inv','SOC0','Xa_fun'};
for i = 1:numel(names), P.(names{i}) = eval(names{i}); end

% states: [id iq xid xiq vd vq v V1 SOC]
x0   = [0 0 0 0 0 0 0 0 SOC0]';
opts = odeset('RelTol',1e-6,'AbsTol',1e-8);
[t, X] = ode15s(@(t,x) ev_model(t,x,P), [0 tf], x0, opts);

Y = zeros(numel(t),14);
for i = 1:numel(t)
    [~, Y(i,:)] = ev_model(t(i), X(i,:)', P);
end
% Y columns: 1 Xa, 2 Tref, 3 Te, 4 id_ref, 5 iq_ref, 6 |v_dq|, 7 Vmax, 8 Pdc, 9 Idc, 10 Vt, 11 Ft, 12 accel, 13 wm, 14 Pmech

fprintf('Final speed: %.1f km/h\n', 3.6*X(end,7));
fprintf('Max |i_d|:   %.3f A\n', max(abs(X(:,1))));
fprintf('Final SOC:   %.2f %%\n', 100*X(end,9));

figure('Name','Overall input-output');
subplot(3,1,1); plot(t,Y(:,1),'LineWidth',1.5); grid on; ylabel('X_a [-]'); title('Input: pedal displacement');
subplot(3,1,2); plot(t,Y(:,2),t,Y(:,3),'LineWidth',1.5); grid on; ylabel('Torque [Nm]'); legend('T_{ref}','T_e');
subplot(3,1,3); plot(t,3.6*X(:,7),'LineWidth',1.5); grid on; ylabel('v [km/h]'); xlabel('t [s]'); title('Output: vehicle speed');

figure('Name','Current loop and voltage');
subplot(3,1,1); plot(t,X(:,1),t,Y(:,4),'--','LineWidth',1.5); grid on; ylabel('i_d [A]'); legend('i_d','i_d^*'); ylim([-10 10]);
subplot(3,1,2); plot(t,X(:,2),t,Y(:,5),'--','LineWidth',1.5); grid on; ylabel('i_q [A]'); legend('i_q','i_q^*');
subplot(3,1,3); plot(t,Y(:,6),t,Y(:,7),'--','LineWidth',1.5); grid on; ylabel('Voltage [V]'); xlabel('t [s]'); legend('|v_{dq}|','V_{dc}/\surd3');

figure('Name','Mechanical');
subplot(2,2,1); plot(t,Y(:,13)*60/(2*pi),'LineWidth',1.5); grid on; ylabel('Motor speed [rpm]'); xlabel('t [s]');
subplot(2,2,2); plot(t,Y(:,12),'LineWidth',1.5); grid on; ylabel('Acceleration [m/s^2]'); xlabel('t [s]');
subplot(2,2,3); plot(t,Y(:,11),'LineWidth',1.5); grid on; ylabel('Tractive force [N]'); xlabel('t [s]');
subplot(2,2,4); plot(t,Y(:,14)/1e3,t,Y(:,8)/1e3,'LineWidth',1.5); grid on; ylabel('Power [kW]'); xlabel('t [s]'); legend('P_{mech}','P_{dc}');

figure('Name','Battery');
subplot(2,2,1); plot(t,Y(:,10),'LineWidth',1.5); grid on; ylabel('V_t [V]'); xlabel('t [s]');
subplot(2,2,2); plot(t,Y(:,9),'LineWidth',1.5); grid on; ylabel('I_{dc} [A]'); xlabel('t [s]');
subplot(2,2,3); plot(t,X(:,9)*100,'LineWidth',1.5); grid on; ylabel('SOC [%]'); xlabel('t [s]');
subplot(2,2,4); plot(t,X(:,8),'LineWidth',1.5); grid on; ylabel('V_1 (RC voltage) [V]'); xlabel('t [s]');

function [dx, y] = ev_model(t, x, P)
    id = x(1); iq = x(2); xid = x(3); xiq = x(4);
    vd = x(5); vq = x(6); v = x(7); V1 = x(8); soc = x(9);

    % accelerator
    Xa = P.Xa_fun(t);
    Tref = P.Tmax*Xa;
    id_ref = 0;
    iq_ref = Tref/(1.5*P.p*P.lam_m);

    % speeds
    wm = P.Gr*v/P.rw;
    we = P.p*wm;

    % PI current loop + decoupling
    ed = id_ref - id;  eq = iq_ref - iq;
    vd_u = P.Kpd*ed + P.Kid*xid - we*P.Lq*iq;
    vq_u = P.Kpq*eq + P.Kiq*xiq + we*(P.Ld*id + P.lam_m);

    % electrical power and Thevenin battery (Vt solved from Vt = Voc - V1 - R0*Pdc/Vt)
    Pe  = 1.5*(vd*id + vq*iq);
    if Pe >= 0, Pdc = Pe/P.eta_i; else, Pdc = Pe*P.eta_i; end
    Voc  = P.V0 + P.kv*(soc - P.SOC0);
    disc = max((Voc - V1)^2 - 4*P.R0*Pdc, 0);
    Vt   = 0.5*((Voc - V1) + sqrt(disc));
    I    = Pdc/Vt;

    % voltage limit with d-axis priority
    Vmax   = Vt/sqrt(3);
    vd_c   = min(max(vd_u, -Vmax), Vmax);
    vq_max = sqrt(Vmax^2 - vd_c^2);
    vq_c   = min(max(vq_u, -vq_max), vq_max);

    % PMSM
    did = (vd - P.R*id + we*P.Lq*iq)/P.Ld;
    diq = (vq - P.R*iq - we*(P.Ld*id + P.lam_m))/P.Lq;
    Te  = 1.5*P.p*(P.lam_m*iq + (P.Ld - P.Lq)*id*iq);

    % integrators (each axis frozen only when its own limit is hit) and inverter lag
    dxid = ed*(abs(vd_u) <= Vmax);
    dxiq = eq*(abs(vq_u) <= vq_max);
    dvd  = (vd_c - vd)/P.tau_inv;
    dvq  = (vq_c - vq)/P.tau_inv;

    % transmission and vehicle
    Ft     = P.eta*P.Gr*Te/P.rw;
    Faero  = 0.5*P.rho*P.Cd*P.Af*(v + P.vw0)*abs(v + P.vw0);
    Froll  = P.m*P.gravity*cos(P.al0)*P.c0*(1 + P.k*v);
    Fgrade = P.m*P.gravity*sin(P.al0);
    Fnet   = Ft - Faero - Froll - Fgrade - P.b_eq*v;
    dv     = Fnet/P.m_eq;
    if v <= 0 && Fnet < 0, dv = 0; end      % no reversing from standstill

    % battery states
    dV1  = -V1/(P.R1*P.C1) + I/P.C1;
    dsoc = -I/P.Qb;

    dx = [did; diq; dxid; dxiq; dvd; dvq; dv; dV1; dsoc];
    y  = [Xa, Tref, Te, id_ref, iq_ref, hypot(vd,vq), Vmax, Pdc, I, Vt, Ft, dv, wm, Te*wm];
end