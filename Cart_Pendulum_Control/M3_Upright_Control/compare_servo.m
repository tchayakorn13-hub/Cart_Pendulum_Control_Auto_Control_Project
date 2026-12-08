function res = compare_servo(varargin)
% COMPARE_SERVO  SERVO tests: metrics, sim2real/sim2sim fits and overlays.
%   res = compare_servo('step_ff_off_hw.mat', 'step_hw.mat')          % any runs
%   res = compare_servo('swing_ff_off_hw.mat', 'swing_hw.mat', ...)
%   res = compare_servo('swing')     % swing_hw.mat, swing_sim_model.mat, swing_sim_mech.mat
%   res = compare_servo(out1, out2)  % SimulationOutput objects
%
%   Each run is cart_pendulum_control.slx in mode 5 (SERVO) with ref_seq
%   from make_ref_input.m, played by SERVO START. A .mat file holds the
%   variable "out" of one run: save('swing_hw.mat', 'out').
%   A name without .mat is a prefix: <prefix>_hw (PLANT = 1),
%   <prefix>_sim_model (PLANT = 2), <prefix>_sim_mech (PLANT = 3); missing
%   files are skipped. Runs are aligned at the press (ref_state first = 1).
%
%   Printed per run:
%     step (v_ref = 0):  %OS, Ts (2 % band about the final value), e_ss
%     other profiles:    max |e| and RMS e while playing, e at the end
%     pendulum swinging: max |theta| while playing, residual swing after
%                        the reference stops
%   With two or more runs: fit (%) of x of every run against the first
%   (sim2real / sim2sim); of theta too if the pendulum swings in all runs.
%   Plots x and x_ref, e = x_ref - x, duty and u_ff, and theta.

[outs, names] = gather(varargin);
R = struct('t', {}, 'x', {}, 'xr', {}, 'vr', {}, 'e', {}, 'th', {}, 'td', {}, 'd', {}, 'uff', {}, 'play', {});
for n = 1:numel(outs)
    out = outs{n};
    mon = getf(out, 'mon');  y = getf(out, 'y');
    [tm, st] = tsd(mon.ref_state);
    t0 = tm(find(st == 1, 1));
    if isempty(t0), error('%s: SERVO START was never played (ref_state never 1).', names{n}); end
    i1 = find(st == 1, 1, 'last');
    [tx, x] = tsd(y.x);  [tt, th] = tsd(y.theta);
    [~, xr] = tsd(mon.x_ref);  [~, vr] = tsd(mon.v_ref);  [~, e] = tsd(mon.e);  [~, uff] = tsd(mon.u_ff);
    [td, d] = tsd(getf(out, 'duty'));
    R(n) = struct('t', tm - t0, 'x', interp1(tx, x, tm), 'xr', xr, 'vr', vr, 'e', e, ...
                  'th', interp1(tt, th, tm), 'td', td - t0, 'd', d, 'uff', uff, ...
                  'play', tm >= t0 & tm <= tm(i1));
end

res = struct('name', names, 'kind', '', 'OS', NaN, 'Ts', NaN, 'ess', NaN, 'emax', NaN, ...
             'erms', NaN, 'eend', NaN, 'swing', NaN, 'residual', NaN, 'fit_x', NaN, 'fit_theta', NaN);
hasp = false(1, numel(R));                       % pendulum swings in run n
for n = 1:numel(R)
    r = R(n);  k = r.play;
    if all(abs(r.vr(k)) < 1e-9)
        res(n).kind = 'step';
        tt = r.t(k);  xr = r.xr(k);  x = r.x(k);
        j = find(abs(diff(xr)) > 1e-6);           % reference jumps
        if isempty(j), continue; end
        j2 = numel(xr);  if numel(j) > 1, j2 = j(2); end
        w  = j(1)+1:j2;                           % first move until the next jump
        D  = xr(w(1)) - xr(j(1));
        yy = (x(w) - x(j(1)))*sign(D);  ts = tt(w) - tt(w(1));
        yf = mean(yy(end - max(1, round(0.1*numel(yy))) + 1:end));
        res(n).OS  = max(0, 100*(max(yy) - abs(D))/abs(D));
        out_band   = find(abs(yy - yf) > 0.02*abs(D), 1, 'last');
        if isempty(out_band), out_band = 0; end
        if yf > 0.5*abs(D), res(n).Ts = ts(min(out_band + 1, numel(ts))); end   % NaN if the cart barely moved
        res(n).ess = (abs(D) - yf)*1000;          % [mm], positive = short of the target
        fprintf('%-26s step %+.0f mm:  %%OS %5.1f %%   Ts(2%%) %.3f s   e_ss %+.1f mm\n', ...
                names{n}, 1000*D, res(n).OS, res(n).Ts, res(n).ess);
    else
        res(n).kind = 'profile';
        res(n).emax = 1000*max(abs(r.e(k)));
        res(n).erms = 1000*rms(r.e(k));
        res(n).eend = 1000*r.e(find(k, 1, 'last'));
        fprintf('%-26s profile:  max|e| %5.1f mm   RMS e %5.1f mm   e at end %+.1f mm\n', ...
                names{n}, res(n).emax, res(n).erms, res(n).eend);
    end
    thd = (r.th - r.th(find(k, 1)))*180/pi;       % swing about the angle at the press
    if max(abs(thd(k))) > 1
        hasp(n) = true;
        moving = find(k & (abs(r.vr) > 1e-9 | [false; abs(diff(r.xr)) > 1e-9]), 1, 'last');
        res(n).swing    = max(abs(thd(k)));
        res(n).residual = max(abs(thd(moving:find(k, 1, 'last'))));
        fprintf('%-26s pendulum: max swing %5.1f deg   residual after the move %5.1f deg\n', ...
                '', res(n).swing, res(n).residual);
    end
end

% ---- sim2real / sim2sim: every run against the first ----
if numel(R) > 1
    T  = min(arrayfun(@(r) r.t(find(r.play, 1, 'last')), R));
    tg = (0:0.002:T)';
    g1 = grid1(R(1), tg);
    for n = 2:numel(R)
        gn = grid1(R(n), tg);
        res(n).fit_x = nrmse(g1.x, gn.x);
        s = sprintf('x fit %5.1f %% (RMS %.1f mm)', res(n).fit_x, 1000*rms(g1.x - gn.x));
        if all(hasp)                              % theta only if every run has the pendulum
            res(n).fit_theta = nrmse(g1.th, gn.th);
            s = [s sprintf('   theta fit %5.1f %% (RMS %.2f deg)', res(n).fit_theta, rms(g1.th - gn.th))]; %#ok<AGROW>
        end
        fprintf('%-26s vs %-26s %s\n', names{1}, names{n}, s);
    end
end

% ---- plot ----
np = 3 + any(hasp);
figure('Name', 'SERVO test');
subplot(np,1,1); hold on
for n = 1:numel(R), plot(R(n).t, 1000*R(n).x, 'LineWidth', 1.2); end
set(gca, 'ColorOrderIndex', 1);
for n = 1:numel(R), plot(R(n).t, 1000*R(n).xr, '--'); end
ylabel('x, x_{ref} (--) [mm]'); grid on; legend(names, 'Interpreter', 'none', 'Location', 'best');
subplot(np,1,2); hold on
for n = 1:numel(R), plot(R(n).t, 1000*R(n).e, 'LineWidth', 1.2); end
ylabel('e [mm]'); grid on
subplot(np,1,3); hold on
for n = 1:numel(R), plot(R(n).td, R(n).d, 'LineWidth', 1.0); end
set(gca, 'ColorOrderIndex', 1);
for n = 1:numel(R), plot(R(n).t, R(n).uff, ':', 'LineWidth', 1.2); end
ylabel('duty, u_{ff} (:)'); grid on
if any(hasp)
    subplot(np,1,4); hold on
    for n = 1:numel(R), plot(R(n).t, R(n).th*180/pi, 'LineWidth', 1.2); end
    ylabel('\theta [deg]'); grid on
end
xlabel('t since SERVO START [s]');
for a = findobj(gcf, 'Type', 'axes')', xlim(a, [-0.2, max(arrayfun(@(r) r.t(find(r.play, 1, 'last')), R)) + 0.5]); end
end

% ---------------------------------------------------------------------
function [outs, names] = gather(args)
outs = {};  names = {};
for n = 1:numel(args)
    a = args{n};
    if (ischar(a) || isstring(a)) && ~endsWith(a, '.mat') && ~isfile(a)
        tags = {'_hw', '_sim_model', '_sim_mech'};
        lbl  = {' (hardware)', ' (Equations)', ' (Simscape)'};
        for k = 1:3
            f = [char(a) tags{k} '.mat'];
            if isfile(f), S = load(f, 'out'); outs{end+1} = S.out; names{end+1} = [f lbl{k}]; end %#ok<AGROW>
        end
    elseif ischar(a) || isstring(a)
        S = load(a, 'out');  outs{end+1} = S.out;  names{end+1} = char(a); %#ok<AGROW>
    else
        outs{end+1} = a;  names{end+1} = sprintf('run %d', n); %#ok<AGROW>
    end
end
if isempty(outs), error('No runs found.'); end
end

function g = grid1(r, tg)
g.x  = interp1(r.t, r.x - r.x(find(r.play, 1)), tg);    % x relative to the press
g.th = interp1(r.t, r.th, tg)*180/pi;
end

function f = nrmse(y, yhat)
f = 100*(1 - norm(y - yhat)/norm(y - mean(y)));          % as the System Identification "fit"
end

function v = getf(out, name)
if isa(out, 'Simulink.SimulationOutput'), v = out.get(name); else, v = out.(name); end
end

function [t, y] = tsd(s)
if isa(s, 'timeseries'), t = s.Time; y = s.Data;
elseif isstruct(s),      t = s.time; y = s.signals.values;
else,                    t = s(:, 1); y = s(:, 2); end
t = double(t(:));  y = double(squeeze(y));  y = y(:);
end
