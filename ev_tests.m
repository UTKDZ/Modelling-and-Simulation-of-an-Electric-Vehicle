clear; clc; close all;
Paramaters;                       % parameter file

SOC0  = 0.8;                      % reference SOC of the battery model
eta   = 0.95;                     % gear efficiency (overrides parameter file)
eta_i = 0.97;                     % inverter efficiency (overrides parameter file)
P_aux = 857;                      % auxiliary load [W]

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

% Test cases: speed profile (t_ref [s], v_ref [km/h]), disturbances and start SOC
S(1) = struct('name','6 % uphill gradient', 't_ref',[0 2 17 80], 'v_ref',[0 0 60 60], ...
              't_d',[0 30 32 55 57 80], 'grade',[0 0 0.06 0.06 0 0], 'wind',[0 0 0 0 0 0], 'soc',0.80);
S(2) = struct('name','10 m/s headwind',     't_ref',[0 2 25 80], 'v_ref',[0 0 90 90], ...
              't_d',[0 30 32 55 57 80], 'grade',[0 0 0 0 0 0], 'wind',[0 0 10 10 0 0], 'soc',0.80);
S(3) = struct('name','Hard stop, 80 % SOC', 't_ref',[0 2 27 35 39.6 50], 'v_ref',[0 0 100 100 0 0], ...
              't_d',[0 50], 'grade',[0 0], 'wind',[0 0], 'soc',0.80);
S(4) = S(3);  S(4).name = 'Hard stop, 96 % SOC';  S(4).soc = 0.96;

names = {'Tmax','p','lam_m','R','Ld','Lq','eta_i','Gr','rw','eta','m','m_eq','b_eq','Cd','Af','rho','gravity','c0','k','R0','R1','C1','Qb','kv','V0','Kpd','Kid','Kpq','Kiq','tau_inv','SOC0','Kpv','Kiv','kV','T_brk','tau_T','Imax','P_aux','v_reg','soc_reg'};
for i = 1:numel(names), P.(names{i}) = eval(names{i}); end

opts = odeset('RelTol',1e-6,'AbsTol',1e-8,'MaxStep',0.1);

for c = 1:numel(S)
    P.t_ref = S(c).t_ref;   P.v_ref = S(c).v_ref/3.6;
    P.t_d   = S(c).t_d;     P.grade = S(c).grade;    P.wind = S(c).wind;

    % states: [id iq xid xiq vd vq v V1 SOC xv Tcmd]
    x0 = [0 0 0 0 0 0 0 0 S(c).soc 0 0]';
    [t, X] = ode15s(@(t,x) ev_model(t,x,P), [0 P.t_ref(end)], x0, opts);

    Y = zeros(numel(t),19);
    for i = 1:numel(t)
        [~, y] = ev_model(t(i), X(i,:)', P);
        Y(i,:) = y;
    end

    err  = 3.6*(Y(:,1) - X(:,7));
    after = t > P.t_ref(3);          % ignore the initial acceleration
    fprintf('--- %s ---\n', S(c).name);
    fprintf('Max speed error:   %.2f km/h\n', max(abs(err(after))));
    fprintf('Final speed:       %.2f km/h\n', 3.6*X(end,7));
    fprintf('Peak torque:       %.1f Nm, min torque: %.1f Nm\n', max(Y(:,3)), min(Y(:,3)));
    fprintf('Max current:       %.1f A\n', max(hypot(X(:,1), X(:,2))));
    fprintf('Peak brake force:  %.0f N\n', max(Y(:,15)));
    fprintf('Regenerated:       %.1f Wh\n', trapz(t, max(-Y(:,16),0))/3600);

    figure('Name',S(c).name);
    subplot(3,2,1); plot(t,3.6*Y(:,1),'--',t,3.6*X(:,7),'LineWidth',1.5); grid on; ylabel('v [km/h]'); legend('v^*','v','Location','northwest'); title(S(c).name);
    subplot(3,2,2); plot(t,err,'LineWidth',1.5); grid on; ylabel('Speed error [km/h]');
    subplot(3,2,3); plot(t,Y(:,3),'LineWidth',1.5); grid on; ylabel('T_e [Nm]');
    subplot(3,2,4); plot(t,X(:,1),t,X(:,2),'LineWidth',1.5); grid on; ylabel('Current [A]'); legend('i_d','i_q','Location','northwest');
    subplot(3,2,5); plot(t,Y(:,15),'LineWidth',1.5); grid on; ylabel('Friction brake [N]'); xlabel('t [s]');
    subplot(3,2,6); plot(t,Y(:,8)/1e3,'LineWidth',1.5); grid on; ylabel('P_{dc} [kW]'); xlabel('t [s]');
end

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
    % disturbances (unknown to the controller)
    al = atan(interp1(P.t_d, P.grade, t, 'linear', 0));
    vw = interp1(P.t_d, P.wind,  t, 'linear', 0);

    % gear loss always reduces the power passed on (driving or regenerating)
    if Te >= 0, Ft = P.eta*P.Gr*Te/P.rw; else, Ft = P.Gr*Te/(P.eta*P.rw); end
    Faero  = 0.5*P.rho*P.Cd*P.Af*(v + vw)*abs(v + vw);
    Froll  = P.m*P.gravity*cos(al)*P.c0*(1 + P.k*v);
    Fgrade = P.m*P.gravity*sin(al);
    % rolling resistance and brake oppose motion and fade out smoothly at v = 0
    Fnet   = Ft - (Fbrake + Froll)*tanh(v/0.1) - Faero - Fgrade - P.b_eq*v;
    dv     = Fnet/P.m_eq;

    % battery states
    dV1  = -V1/(P.R1*P.C1) + I/P.C1;
    dsoc = -I/P.Qb;

    dx = [did; diq; dxid; dxiq; dvd; dvq; dv; dV1; dsoc; dxv; dTcmd];
    y  = [vr, Tref, Te, id_ref, iq_ref, hypot(vd,vq), Vmax, Pdc, I, Vt, Ft, dv, wm, Te*wm, Fbrake, Pm, Voc*I, al, vw];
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