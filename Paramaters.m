% Accelerator
Tmax  = 240;     % maximum motor torque [Nm]

% PMSM
p     = 4;       % pole pairs [-] (8-pole machine)
lam_m = 0.08;    % permanent magnet flux linkage [Wb]
R     = 0.025;   % stator phase resistance [Ohm]
Ld    = 4e-4;    % d-axis inductance [H] (0.40 mH)
Lq    = 4e-4;    % q-axis inductance [H] (Lq = Ld for surface PMSM)

% Inverter
Ts    = 1e-4;    % switching period [s] (10 kHz PWM)
eta_i = 1;       % inverter efficiency [-] (ideal)

% Transmission
Gr    = 8.5;     % total gear ratio, motor speed / wheel speed [-]
rw    = 0.33;    % wheel radius [m] (approx. 205/55 R16 / 215/55 R17 rolling radius)
eta   = 1;       % gear efficiency [-] (ideal)
Jm    = 0;       % rotor + gear inertia, motor side [kg m^2] (neglected, so m_eq = m)
Bm    = 0;       % viscous friction, motor side [Nm s/rad] (neglected, so b_eq = 0)
% Vehicle
m     = 1650;    % vehicle mass [kg]
Cd    = 0.26;    % aerodynamic drag coefficient [-]
Af    = 2.35;    % frontal area [m^2]
mu    = 0.010;   % rolling resistance coefficient [-]
rho   = 1.2041;  % air density [kg/m^3]
gravity     = 9.81;    % gravity [m/s^2]
c0    = mu;      % rolling resistance, constant part [-]
k     = 0;       % rolling resistance speed dependence [s/m] (constant mu)
m_eq  = m + eta*Gr^2*Jm/rw^2;   % equals m
b_eq  = eta*Gr^2*Bm/rw^2;       % equals 0

% Battery (Thevenin, 1 RC)
R0    = 0.06;    % series resistance [Ohm] (pack-level)
R1    = 0.03;    % polarisation resistance [Ohm]
C1    = 2500;    % polarisation capacitance [F] (tau_1 = R1*C1 = 75 s)
Qb    = 160*3600;% capacity [As] 
kv    = 0.4;     % dVoc/dSOC at operating SOC [V]
V0    = 380;     % operating terminal voltage [V]

% Operating point (choose these three)
v0    = 20;      % vehicle speed [m/s] (72 km/h)
al0   = 0;       % road angle [rad]
vw0   = 0;       % headwind speed [m/s]

% Operating point (derived, consistent steady state; do not enter)
wm0   = Gr*v0/rw;                                              % motor speed [rad/s]
Ft0   = 0.5*rho*Cd*Af*(v0+vw0)^2 + m*gravity*cos(al0)*c0*(1+k*v0) + m*gravity*sin(al0);  % tractive force [N]
Te0   = Ft0*rw/(eta*Gr);                                       % motor torque [Nm]
id0   = 0;                                                     % d-axis current [A]
iq0   = Te0/(1.5*p*lam_m);                                     % q-axis current [A]
vd0   = R*id0 - p*wm0*Lq*iq0;                                  % d-axis voltage [V]
vq0   = R*iq0 + p*wm0*(Ld*id0 + lam_m);                        % q-axis voltage [V]
I0    = 1.5*(vd0*id0 + vq0*iq0)/(eta_i*V0);                    % DC current [A]