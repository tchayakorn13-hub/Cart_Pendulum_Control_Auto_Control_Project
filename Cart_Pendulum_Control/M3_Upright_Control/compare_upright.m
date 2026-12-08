function res = compare_upright(varargin)
% COMPARE_UPRIGHT  Upright tests U1 to U4: metrics, sim2real table and overlays.
%   res = compare_upright('swingup')    % swingup_hw.mat, swingup_sim_model.mat, swingup_sim_mech.mat
%   res = compare_upright('pd_hold')    % U3: also the time until the cart reaches X_SOFT
%   res = compare_upright('pp_hold_hw.mat', 'pd_hold_hw.mat')   % any runs
%   res = compare_upright(out1, out2)   % SimulationOutput objects
%
%   Each run is cart_pendulum_control.slx in AUTO with CONTROL on. A .mat
%   file holds the variable "out" of one run: save('pp_hold_hw.mat', 'out').
%   A name without .mat is a prefix: <prefix>_hw (PLANT = 1),
%   <prefix>_sim_model (PLANT = 2), <prefix>_sim_mech (PLANT = 3); missing
%   files are skipped. Runs are aligned at the start of the swing-up (first
%   mode 1) when every run has one, as in 'swingup'; otherwise at the catch
%   (first entry to mode 3, STAB).
%
%   Printed per run, over the hold (from the catch until the pendulum
%   falls, a limit switch trips, or the record ends):
%     hold time and how it ended
%     max |phi|, RMS phi, max |x|, RMS x, max |a_cmd|, % of time at ALIM
%     swing-up runs (mode 1 before the catch): time from CONTROL on to the catch
%     time from the catch until |x| first reaches X_SOFT (U3 drift)
%   Plots phi, x and a_cmd for 0 <= t <= 15 s (the sim Stop Time) after the
%   alignment point, with the mode below.

TMAX   = 15;                         % plot window [s] = Stop Time of PLANT 2, 3
X_SOFT = basevar('X_SOFT', 0.15);    % soft end stop [m]
ALIM   = basevar('ALIM', 8);         % acceleration command limit [m/s^2]

[outs, names] = gather(varargin);
R = struct('t', {}, 'mode', {}, 'phi', {}, 'x', {}, 'a', {}, 'hold', {}, 'tm', {}, 'tc', {}, 'ts', {});
res = struct('name', names, 'hold', NaN, 'ended', '', 'phimax', NaN, 'phirms', NaN, ...
             'xmax', NaN, 'xrms', NaN, 'amax', NaN, 'asat', NaN, 't_catch', NaN, 't_xsoft', NaN);
for n = 1:numel(outs)
    out = outs{n};
    mon = getf(out, 'mon');  y = getf(out, 'y');
    [tm, md]  = tsd(mon.mode);  md = round(md);
    [~, phi]  = tsd(mon.phi);   [~, a] = tsd(mon.a_cmd);
    [tx, x]   = tsd(y.x);       x = interp1(tx, x, tm);
    i0 = find(md == 3, 1);
    if isempty(i0), error('%s: never reached STAB (mode 3).', names{n}); end
    i1 = i0 - 1 + find(md(i0:end) ~= 3, 1) - 1;          % last sample in STAB
    if isempty(i1)
        i1 = numel(md);  ended = 'still holding at the end';
    elseif md(i1 + 1) == 9
        ended = 'TRIP (limit switch)';
    elseif md(i1 + 1) == 0
        ended = 'CONTROL switched off';
    else
        ended = 'fell, |phi| > 30 deg';
    end
    k = false(size(tm));  k(i0:i1) = true;
    t = tm - tm(i0);                     % time since the catch
    j1 = find(md(1:i0) == 1, 1);         % swing-up: CONTROL on starts mode 1
    ts = NaN;                            % (a brief mode 1 before a THETA0 start is not a swing-up)
    if ~isempty(j1) && tm(i0) - tm(j1) > 0.5, ts = tm(j1); end
    R(n) = struct('t', t, 'mode', md, 'phi', phi, 'x', x, 'a', a, 'hold', k, ...
                  'tm', tm, 'tc', tm(i0), 'ts', ts);

    r = res(n);
    r.hold   = t(i1);  r.ended = ended;
    r.phimax = max(abs(phi(k)))*180/pi;  r.phirms = rms(phi(k))*180/pi;
    r.xmax   = 1000*max(abs(x(k)));      r.xrms   = 1000*rms(x(k));
    r.amax   = max(abs(a(k)));           r.asat   = 100*mean(abs(a(k)) >= 0.99*ALIM);
    if ~isnan(ts), r.t_catch = tm(i0) - ts; end
    js = find(k & abs(x) >= X_SOFT, 1);
    if ~isempty(js), r.t_xsoft = t(js); end
    res(n) = r;

    fprintf('%-30s hold %6.1f s (%s)\n', names{n}, r.hold, ended);
    fprintf('%-30s phi: max %5.1f deg, RMS %5.2f deg   x: max %5.1f mm, RMS %5.1f mm\n', '', ...
            r.phimax, r.phirms, r.xmax, r.xrms);
    fprintf('%-30s a_cmd: max %4.1f m/s^2, %4.1f %% of the hold at ALIM = %g\n', '', r.amax, r.asat, ALIM);
    if ~isnan(r.t_catch), fprintf('%-30s swing-up: CONTROL on to catch %.1f s\n', '', r.t_catch); end
    if ~isnan(r.t_xsoft), fprintf('%-30s cart reached X_SOFT = %.2f m %.1f s after the catch\n', '', X_SOFT, r.t_xsoft); end
end

% ---- align: swing-up start if every run has one, else the catch ----
swing = all(~isnan([R.ts]));
for n = 1:numel(R)
    if swing, R(n).t = R(n).tm - R(n).ts; end
end
if swing, tlbl = 't since the swing-up start (mode 1) [s]'; else, tlbl = 't since the catch [s]'; end

% ---- plot ----
figure('Name', 'Upright test');
lbl = {'\phi [deg]', 'x [mm]', 'a_{cmd} [m/s^2]', 'mode'};
sc  = [180/pi, 1000, 1, 1];
fld = {'phi', 'x', 'a', 'mode'};
for p = 1:4
    subplot(4,1,p); hold on
    for n = 1:numel(R)
        j = R(n).t >= 0 & R(n).t <= TMAX;   % alignment point to the sim Stop Time
        plot(R(n).t(j), sc(p)*R(n).(fld{p})(j), 'LineWidth', 1.2);
    end
    ylabel(lbl{p}); grid on
end
subplot(4,1,2); yline(1000*X_SOFT*[-1 1], 'k:');
subplot(4,1,3); yline(ALIM*[-1 1], 'k:');
subplot(4,1,4); yticks([0 1 2 3 9]); ylim([-0.5 9.5]);
subplot(4,1,1); legend(names, 'Interpreter', 'none', 'Location', 'best');
xlabel(subplot(4,1,4), tlbl);
t2 = max(arrayfun(@(r) r.t(find(r.hold, 1, 'last')), R)) + 1;
for ax = findobj(gcf, 'Type', 'axes')', xlim(ax, [0, min(t2, TMAX)]); end
end

% ---------------------------------------------------------------------
function v = basevar(name, default)
try, v = evalin('base', name); catch, v = default; end
end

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

function v = getf(out, name)
if isa(out, 'Simulink.SimulationOutput'), v = out.get(name); else, v = out.(name); end
end

function [t, y] = tsd(s)
if isa(s, 'timeseries'), t = s.Time; y = s.Data;
elseif isstruct(s),      t = s.time; y = s.signals.values;
else,                    t = s(:, 1); y = s(:, 2); end
t = double(t(:));  y = double(squeeze(y));  y = y(:);
end
