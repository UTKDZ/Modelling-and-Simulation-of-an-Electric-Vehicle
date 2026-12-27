% ev_run_sim.m : run the Simulink model and print the same results as ev_nedc.m
ev_init;
out = sim('ev_control_model');

g = @(name) squeeze(out.(['log_' name]).Data);
t = out.log_v.Time;
v = g('v');  vr = g('vr');  id = g('id');  iq = g('iq');  Te = g('Te');
Pdc = g('Pdc');  Pm = g('Pm');  Pint = g('Pint');  soc = g('soc');

dist = trapz(t, v)/1000;
fprintf('Max speed error: %.2f km/h\n', 3.6*max(abs(vr - v)));
fprintf('Min i_d:         %.1f A\n', min(id));
fprintf('Max current:     %.1f A\n', max(hypot(id, iq)));
fprintf('Peak torque:     %.1f Nm, min torque: %.1f Nm\n', max(Te), min(Te));
fprintf('Final SOC:       %.3f %%\n', 100*soc(end));
fprintf('Peak brake force: %.0f N\n', max(g('Fbrake')));
fprintf('Distance:        %.2f km\n', dist);
fprintf('Regenerated:     %.0f Wh\n', trapz(t, max(-Pm, 0))/3600);
fprintf('Consumption:     %.1f Wh/km\n', trapz(t, Pint)/3600/dist);

figure('Name','Simulink results');
subplot(4,1,1); plot(t, 3.6*vr, '--', t, 3.6*v, 'LineWidth', 1.5); grid on; ylabel('v [km/h]'); legend('v^*','v','Location','northwest');
subplot(4,1,2); plot(t, id, t, iq, 'LineWidth', 1.5); grid on; ylabel('Current [A]'); legend('i_d','i_q','Location','northwest');
subplot(4,1,3); plot(t, Pdc/1e3, 'LineWidth', 1.5); grid on; ylabel('P_{dc} [kW]');
subplot(4,1,4); plot(t, 100*soc, 'LineWidth', 1.5); grid on; ylabel('SOC [%]'); xlabel('t [s]');
