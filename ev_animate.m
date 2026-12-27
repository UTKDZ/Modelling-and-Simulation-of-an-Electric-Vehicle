% ev_animate.m : animate the car and its signals from the Simulink results
% Run ev_run_sim first (if "out" is missing, the model is simulated here).

%% settings
tStart    = 0;       % [s] first simulated time shown
tEnd      = 1180;    % [s] last simulated time shown
speedup   = 20;      % simulated seconds per second of playback
fps       = 20;      % frames per second
saveVideo = true;   % true: write ev_animation.mp4
saveGif   = true;   % true: write ev_animation.gif 

%% data
if ~exist('out', 'var')
    ev_init;
    out = sim('ev_control_model');
end
[t, iu] = unique(out.log_v.Time);
get_sig = @(name) reshape(squeeze(out.(['log_' name]).Data), [], 1);
tf = (tStart : speedup/fps : min(tEnd, t(end)))';      % frame times
names = {'v','vr','id','iq','Pdc','Pm','soc','Fbrake'};
for i = 1:numel(names)
    y = get_sig(names{i});
    S.(names{i}) = interp1(t, y(iu), tf);
end
acc  = gradient(S.v, speedup/fps);
dist = cumtrapz(tf, S.v)/1000;                          % [km] in the shown window
vmax = max(max(S.vr), 1);

%% figure
fig = figure('Name', 'EV animation', 'Position', [100 60 1000 720], 'Resize', 'off');
tl  = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% car scene
ax = nexttile(tl, [1 2]); hold(ax, 'on'); axis(ax, 'equal');
xlim(ax, [-8 8]); ylim(ax, [-0.6 3.2]); axis(ax, 'off');
patch(ax, [-8 8 8 -8], [-0.45 -0.45 0 0], [0.35 0.35 0.35], 'EdgeColor', 'none');
dashX = -12:4:12;
road  = hgtransform('Parent', ax);
for x = dashX
    patch('Parent', road, 'XData', x + [0 2 2 0], 'YData', [-0.26 -0.26 -0.18 -0.18], ...
          'FaceColor', 'w', 'EdgeColor', 'none');
end
body = [-2.3 0.45; -2.3 1.05; -1.6 1.15; -0.9 1.75; 0.7 1.75; 1.4 1.15; 2.3 0.95; 2.35 0.45];
patch(ax, body(:,1), body(:,2), [0.10 0.45 0.80], 'EdgeColor', 'none');
patch(ax, [-1.35 -0.8 -0.1 -0.1], [1.18 1.62 1.62 1.18], [0.75 0.88 1.00], 'EdgeColor', 'none');
patch(ax, [ 0.05 0.05 0.65 1.2], [1.18 1.62 1.62 1.18], [0.75 0.88 1.00], 'EdgeColor', 'none');
brakeLamp = patch(ax, [-2.34 -2.22 -2.22 -2.34], [0.78 0.78 1.00 1.00], [0.4 0 0], 'EdgeColor', 'none');

wheelX = [-1.45 1.45];  wheelY = 0.45;  th = linspace(0, 2*pi, 40);
for w = 1:2
    wheel(w) = hgtransform('Parent', ax); %#ok<SAGROW>
    patch('Parent', wheel(w), 'XData', 0.45*cos(th), 'YData', 0.45*sin(th), ...
          'FaceColor', [0.2 0.2 0.2], 'EdgeColor', [0.6 0.6 0.6]);
    patch('Parent', wheel(w), 'XData', 0.26*cos(th), 'YData', 0.26*sin(th), ...
          'FaceColor', [0.8 0.8 0.8], 'EdgeColor', 'none');
    for a = [0 pi/2]
        line('Parent', wheel(w), 'XData', 0.26*cos(a)*[-1 1], 'YData', 0.26*sin(a)*[-1 1], ...
             'Color', [0.2 0.2 0.2], 'LineWidth', 2);
    end
end
info   = text(ax, -7.8, 2.85, '', 'FontSize', 12, 'FontWeight', 'bold');
status = text(ax,  7.8, 2.85, '', 'FontSize', 12, 'FontWeight', 'bold', ...
              'HorizontalAlignment', 'right');

% signal plots
xl = [tf(1) tf(end)];
pad = @(y) [min(y) - 0.05*(max(y)-min(y)) - 0.1, max(y) + 0.05*(max(y)-min(y)) + 0.1];

a1 = nexttile(tl); hold(a1, 'on'); grid(a1, 'on'); title(a1, 'Speed [km/h]');
h.vr = plot(a1, NaN, NaN, '--', 'LineWidth', 1.2);
h.v  = plot(a1, NaN, NaN, 'LineWidth', 1.2);
xlim(a1, xl); ylim(a1, [0 3.6*vmax*1.15]); legend(a1, 'reference', 'actual', 'Location', 'northwest');

a2 = nexttile(tl); hold(a2, 'on'); grid(a2, 'on'); title(a2, 'Motor current [A]');
h.id = plot(a2, NaN, NaN, 'LineWidth', 1.2);
h.iq = plot(a2, NaN, NaN, 'LineWidth', 1.2);
xlim(a2, xl); ylim(a2, pad([S.id; S.iq])); legend(a2, 'i_d', 'i_q', 'Location', 'northwest');

a3 = nexttile(tl); hold(a3, 'on'); grid(a3, 'on'); title(a3, 'Battery power [kW]'); xlabel(a3, 't [s]');
h.P = plot(a3, NaN, NaN, 'LineWidth', 1.2);
xlim(a3, xl); ylim(a3, pad(S.Pdc/1e3));

a4 = nexttile(tl); hold(a4, 'on'); grid(a4, 'on'); title(a4, 'State of charge [%]'); xlabel(a4, 't [s]');
h.soc = plot(a4, NaN, NaN, 'LineWidth', 1.2);
xlim(a4, xl); ylim(a4, pad(100*S.soc));

%% animate
if saveVideo
    vw = VideoWriter('ev_animation.mp4', 'MPEG-4');
    vw.FrameRate = fps;
    open(vw);
end
roadPos = 0;  ang = 0;
clock0 = tic;
for k = 1:numel(tf)
    if ~ishandle(fig), break; end

    % motion is scaled with speed (not to scale, so it stays visible)
    roadPos = mod(roadPos + 1.6*S.v(k)/vmax, 4);
    ang     = ang + (35*pi/180)*S.v(k)/vmax;
    road.Matrix = makehgtform('translate', [-roadPos 0 0]);
    for w = 1:2
        wheel(w).Matrix = makehgtform('translate', [wheelX(w) wheelY 0])*makehgtform('zrotate', -ang);
    end

    braking = acc(k) < -0.1 && S.v(k) > 0.2;
    if S.v(k) < 0.2
        state = 'Stopped';
    elseif braking && S.Pm(k) < -500
        state = 'Regenerative braking';
    elseif braking && S.Fbrake(k) > 100
        state = 'Friction braking';
    elseif braking
        state = 'Slowing';
    elseif acc(k) > 0.1
        state = 'Accelerating';
    else
        state = 'Cruising';
    end
    if braking, brakeLamp.FaceColor = [1 0 0]; else, brakeLamp.FaceColor = [0.4 0 0]; end
    status.String = state;
    info.String = sprintf('t = %4.0f s    %5.1f km/h    %.2f km    SOC %.2f %%', ...
                          tf(k), 3.6*S.v(k), dist(k), 100*S.soc(k));

    set(h.vr,  'XData', tf(1:k), 'YData', 3.6*S.vr(1:k));
    set(h.v,   'XData', tf(1:k), 'YData', 3.6*S.v(1:k));
    set(h.id,  'XData', tf(1:k), 'YData', S.id(1:k));
    set(h.iq,  'XData', tf(1:k), 'YData', S.iq(1:k));
    set(h.P,   'XData', tf(1:k), 'YData', S.Pdc(1:k)/1e3);
    set(h.soc, 'XData', tf(1:k), 'YData', 100*S.soc(1:k));
    drawnow;

    if saveVideo, writeVideo(vw, getframe(fig)); end
    if saveGif
        [im, map] = rgb2ind(frame2im(getframe(fig)), 256);
        if k == 1
            imwrite(im, map, 'ev_animation.gif', 'gif', 'LoopCount', Inf, 'DelayTime', 1/fps);
        else
            imwrite(im, map, 'ev_animation.gif', 'gif', 'WriteMode', 'append', 'DelayTime', 1/fps);
        end
    end
    if ~saveVideo && ~saveGif
        pause(max(0, k/fps - toc(clock0)));
    end
end
if saveVideo, close(vw); end