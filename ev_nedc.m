clear; clc; close all;
Paramaters;                       % parameter file

SOC0 = 0.8;
eta   = 0.95;           % gear efficiency (overrides parameter file)
eta_i = 0.97;           % inverter efficiency (overrides parameter file)
P_aux = 857;            % auxiliary load [W] (Schaltz, Table 1)

% NEDC = 4 x ECE-15 (195 s each) + EUDC (400 s);  speeds in km/h
te = [0 11 15 23 28 49 61 85 96 117 143 155 163 176 188 195];
ve = [0  0 15 15  0  0 32 32  0   0  50  50  35  35   0   0];
tu = [0 20 61 111 119 188 201 251 286 316 336 346 362 370 380 400];
vu = [0  0 70  70  50  50  70  70 100 100 120 120  80  50   0   0];
t_ref = 0;  v_ref = 0;
for i = 0:3
    t_ref = [t_ref, te(2:end) + 195*i];
    v_ref = [v_ref, ve(2:end)];
end
t_ref = [t_ref, tu(2:end) + 780];
v_ref = [v_ref, vu(2:end)]/3.6;             % [m/s]
tf = t_ref(end);                            % 1180 s

wc  = 2*pi/(20*Ts);
Kpd = wc*Ld;  Kid = wc*R;
Kpq = wc*Lq;  Kiq = wc*R;
tau_inv = 1.5*Ts;

wv  = 1;                % speed loop bandwidth [rad/s]
Kpv = m_eq*wv;          % [N per m/s]
Kiv = Kpv*wv/5;         % [N per m]

kV      = 0.95;         % share of voltage limit used by the current reference
T_brk   = 1000;         % max total braking demand, motor-side [Nm]
tau_T   = 0.1;          % torque demand filter time constant [s]
Imax    = Tmax/(1.5*p*lam_m);   % stator current limit [A]
v_reg   = [5 10]/3.6;   % regen: zero below 5 km/h, full above 10 km/h
soc_reg = [0.90 0.95];  % regen: full below 90 % SOC, zero above 95 %

names = {'Tmax','p','lam_m','R','Ld','Lq','eta_i','Gr','rw','eta','m','m_eq','b_eq','Cd','Af','rho','gravity','c0','k','R0','R1','C1','Qb','kv','V0','al0','vw0','Kpd','Kid','Kpq','Kiq','tau_inv','SOC0','Kpv','Kiv','t_ref','v_ref','kV','T_brk','tau_T','Imax','P_aux','v_reg','soc_reg'};
for i = 1:numel(names), P.(names{i}) = eval(names{i}); end

% states: [id iq xid xiq vd vq v V1 SOC xv Tcmd]
x0   = [0 0 0 0 0 0 0 0 SOC0 0 0]';
opts = odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',0.1);
[t, X] = ode15s(@(t,x) ev_model(t,x,P), [0 tf], x0, opts);

Y = zeros(numel(t),17);
for i = 1:numel(t)
    [~, Y(i,:)] = ev_model(t(i), X(i,:)', P);
end
% Y columns: 1 v_ref, 2 Tref, 3 Te, 4 id_ref, 5 iq_ref, 6 |v_dq|, 7 Vmax, 8 Pdc, 9 Idc, 10 Vt, 11 Ft, 12 accel, 13 wm, 14 Pmech, 15 F_brake, 16 P_motor_dc, 17 P_battery_internal

err = 3.6*(Y(:,1) - X(:,7));
fprintf('Max speed error: %.2f km/h\n', max(abs(err)));
fprintf('Min i_d:         %.1f A\n', min(X(:,1)));
fprintf('Max current:     %.1f A\n', max(hypot(X(:,1), X(:,2))));
fprintf('Peak torque:     %.1f Nm, min torque: %.1f Nm\n', max(Y(:,3)), min(Y(:,3)));
fprintf('Final SOC:       %.3f %%\n', 100*X(end,9));
fprintf('Peak brake force: %.0f N\n', max(Y(:,15)));

dist    = trapz(t, X(:,7))/1000;                 % [km]
E_term  = trapz(t, Y(:,8))/3600;                 % [Wh] at battery terminals, net
E_int   = trapz(t, Y(:,17))/3600;                % [Wh] drawn from cells, incl. battery losses
E_regen = trapz(t, max(-Y(:,16), 0))/3600;       % [Wh] recovered by motor
E_aux   = P_aux*tf/3600;                         % [Wh]
fprintf('Distance:          %.2f km\n', dist);
fprintf('Net energy:        %.0f Wh (terminals), %.0f Wh (cells)\n', E_term, E_int);
fprintf('Regenerated:       %.0f Wh\n', E_regen);
fprintf('Auxiliary:         %.0f Wh\n', E_aux);
fprintf('Consumption:       %.1f Wh/km\n', E_int/dist);

figure('Name','Speed tracking');
subplot(3,1,1); plot(t,3.6*Y(:,1),'--',t,3.6*X(:,7),'LineWidth',1.5); grid on; ylabel('v [km/h]'); legend('v^*','v','Location','northwest'); title('Input: speed reference, output: vehicle speed');
subplot(3,1,2); plot(t,err,'LineWidth',1.5); grid on; ylabel('Error [km/h]');
subplot(3,1,3); plot(t,Y(:,2),t,Y(:,3),'--','LineWidth',1.5); grid on; ylabel('Torque [Nm]'); xlabel('t [s]'); legend('T_{ref}','T_e');

figure('Name','Current loop and voltage');
subplot(3,1,1); plot(t,X(:,1),t,Y(:,4),'--','LineWidth',1.5); grid on; ylabel('i_d [A]'); legend('i_d','i_d^*');
subplot(3,1,2); plot(t,X(:,2),t,Y(:,5),'--','LineWidth',1.5); grid on; ylabel('i_q [A]'); legend('i_q','i_q^*');
subplot(3,1,3); plot(t,Y(:,6),t,Y(:,7),'--','LineWidth',1.5); grid on; ylabel('Voltage [V]'); xlabel('t [s]'); legend('|v_{dq}|','V_{dc}/\surd3','Location','northwest');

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
    vd = x(5); vq = x(6); v = x(7); V1 = x(8); soc = x(9); xv = x(10); Tcmd = x(11);

    % electrical power and Thevenin battery (Vt solved from Vt = Voc - V1 - R0*Pdc/Vt)
    Pe  = 1.5*(vd*id + vq*iq);
    if Pe >= 0, Pm = Pe/P.eta_i; else, Pm = Pe*P.eta_i; end
    Pdc = Pm + P.P_aux;                        % battery also feeds auxiliaries
    Voc  = P.V0 + P.kv*(soc - P.SOC0);
    disc = max((Voc - V1)^2 - 4*P.R0*Pdc, 0);
    Vt   = 0.5*((Voc - V1) + sqrt(disc));
    I    = Pdc/Vt;

    Vmax = Vt/sqrt(3);

    % speeds
    wm = P.Gr*v/P.rw;
    we = P.p*wm;

    % speed reference and its slope
    vr  = interp1(P.t_ref, P.v_ref, t, 'linear', P.v_ref(end));
    k   = find(P.t_ref <= t, 1, 'last');
    k   = min(k, numel(P.t_ref)-1);
    avr = (P.v_ref(k+1) - P.v_ref(k)) / (P.t_ref(k+1) - P.t_ref(k));

    % driver: PI speed controller with road-load feedforward
    ev   = vr - v;
    Fff  = P.m_eq*avr + 0.5*P.rho*P.Cd*P.Af*vr^2 + P.m*P.gravity*P.c0*tanh(vr/0.1);
    Tu   = (Fff + P.Kpv*ev + P.Kiv*xv)*P.rw/(P.eta*P.Gr);
    Tdem = min(max(Tu, -P.T_brk), P.Tmax);      % raw torque demand
    dTcmd = (Tdem - Tcmd)/P.tau_T;              % filtered demand (no torque steps)

    % Voltage limit in the (i_d, i_q) plane is a circle: centre (a, b), radius r
    Z2 = P.R^2 + (we*P.Ld)^2;
    a  = -we^2*P.Ld*P.lam_m/Z2;
    b  = -we*P.R*P.lam_m/Z2;
    r  = P.kV*Vmax/sqrt(Z2);

    % i_q range allowed by both the voltage circle and the current circle
    iq_hi = iq_limit(a, b, r, P.Imax,  1);
    iq_lo = iq_limit(a, b, r, P.Imax, -1);

    % regeneration limits: fade out at low speed and at high state of charge
    k_v    = min(max((v - P.v_reg(1))/diff(P.v_reg), 0), 1);
    k_soc  = min(max((P.soc_reg(2) - soc)/diff(P.soc_reg), 0), 1);
    Kt     = 1.5*P.p*P.lam_m;
    iq_lo  = max(iq_lo, -k_v*k_soc*P.Tmax/Kt);
    iq_ref = min(max(Tcmd/Kt, iq_lo), iq_hi);
    % least negative i_d that satisfies the voltage limit (zero below base speed)
    id_ref = min(0, a + sqrt(max(r^2 - (iq_ref - b)^2, 0)));

    Tref   = Kt*iq_ref;                                  % motor torque reference
    Fbrake = max(Tref - Tcmd, 0)*P.Gr/(P.eta*P.rw);        % friction brake does the rest

    if vr == 0 && v < 0.05
        dxv = -xv;                                       % reset integrator at standstill
    else
        dxv = ev*~(Tu > min(P.Tmax, Kt*iq_hi) && ev > 0);   % anti-windup
    end

    % PI current loop + decoupling
    ed = id_ref - id;  eq = iq_ref - iq;
    vd_u = P.Kpd*ed + P.Kid*xid - we*P.Lq*iq;
    vq_u = P.Kpq*eq + P.Kiq*xiq + we*(P.Ld*id + P.lam_m);

    % voltage limit with d-axis priority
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
    % gear loss always reduces the power passed on (driving or regenerating)
    if Te >= 0, Ft = P.eta*P.Gr*Te/P.rw; else, Ft = P.Gr*Te/(P.eta*P.rw); end
    Faero  = 0.5*P.rho*P.Cd*P.Af*(v + P.vw0)*abs(v + P.vw0);
    Froll  = P.m*P.gravity*cos(P.al0)*P.c0*(1 + P.k*v);
    Fgrade = P.m*P.gravity*sin(P.al0);
    % rolling resistance and brake oppose motion and fade out smoothly at v = 0
    Fnet   = Ft - (Fbrake + Froll)*tanh(v/0.1) - Faero - Fgrade - P.b_eq*v;
    dv     = Fnet/P.m_eq;

    % battery states
    dV1  = -V1/(P.R1*P.C1) + I/P.C1;
    dsoc = -I/P.Qb;

    dx = [did; diq; dxid; dxiq; dvd; dvq; dv; dV1; dsoc; dxv; dTcmd];
    y  = [vr, Tref, Te, id_ref, iq_ref, hypot(vd,vq), Vmax, Pdc, I, Vt, Ft, dv, wm, Te*wm, Fbrake, Pm, Voc*I];
end

% Largest (sgn = +1) or most negative (sgn = -1) i_q inside both circles
function iq = iq_limit(a, b, r, Imax, sgn)
    if a^2 + (sgn*Imax - b)^2 <= r^2            % current limit only
        iq = sgn*Imax;
    elseif a^2 + (b + sgn*r)^2 <= Imax^2        % voltage limit only (deep field weakening)
        iq = b + sgn*r;
    else                                        % intersection of the two circles
        d2 = a^2 + b^2;
        c  = (Imax^2 + d2 - r^2)/2;
        h  = sqrt(max(Imax^2 - c^2/d2, 0));
        iq = b*c/d2 - sgn*h*a/sqrt(d2);
    end
end