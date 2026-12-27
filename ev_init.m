% ev_init.m : parameters for ev_control_model (run automatically by the model)
Paramaters;

SOC0  = 0.8;            % reference SOC of the battery model
eta   = 0.95;           % gear efficiency (overrides parameter file)
eta_i = 0.97;           % inverter efficiency (overrides parameter file)
P_aux = 857;            % auxiliary load [W]

wc  = 2*pi/(20*Ts);
Kpd = wc*Ld;  Kid = wc*R;
Kpq = wc*Lq;  Kiq = wc*R;
tau_inv = 1.5*Ts;
wv  = 1;  Kpv = m_eq*wv;  Kiv = Kpv*wv/5;

kV      = 0.95;
T_brk   = 1000;
tau_T   = 0.1;
Imax    = Tmax/(1.5*p*lam_m);
v_reg   = [5 10]/3.6;
soc_reg = [0.90 0.95];

% NEDC = 4 x ECE-15 + EUDC (speeds in km/h)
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
v_ref = [v_ref, vu(2:end)]/3.6;

names = {'Tmax','p','lam_m','R','Ld','Lq','eta_i','Gr','rw','eta','m','m_eq','b_eq','Cd','Af','rho','gravity','c0','k','R0','R1','C1','Qb','kv','V0','al0','vw0','Kpd','Kid','Kpq','Kiq','tau_inv','SOC0','Kpv','Kiv','t_ref','v_ref','kV','T_brk','tau_T','Imax','P_aux','v_reg','soc_reg'};
P = struct();
for i = 1:numel(names), P.(names{i}) = eval(names{i}); end
