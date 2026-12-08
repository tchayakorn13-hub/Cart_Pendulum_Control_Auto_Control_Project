function fit = compare_sim2real(hwFile, modelFile, mechFile, Tlen)
% COMPARE_SIM2REAL  Overlay the hardware and the two sim models for the same test_seq.
%   fit = compare_sim2real
%   fit = compare_sim2real('val_hw.mat', 'val_sim_model.mat', 'val_sim_mech.mat')
%
%   Each .mat file holds the variable "out" from one run of
%   cart_pendulum_control.slx in which test_player played test_seq
%   (make_validation_input, TEST TYPE = Duty):
%     val_hw.mat         PLANT = 1, the hardware           save('val_hw.mat', 'out')
%     val_sim_model.mat  PLANT = 2, Sim Model (Equations)  save('val_sim_model.mat', 'out')
%     val_sim_mech.mat   PLANT = 3, your Simscape model    save('val_sim_mech.mat', 'out')
%   With no arguments these three names are used. A missing file (or '')
%   is skipped; at least two runs are needed. Every available pair is
%   compared, the first named run being the reference:
%     sim2real  hardware vs Equations, hardware vs Simscape
%     sim2sim   Equations vs Simscape
%   Each run is aligned at the moment TEST START was pressed (test status
%   1 in mon; first nonzero duty if mon has no test status), so the runs
%   need not start at the same time.
%   Tlen  length compared [s] (default: the shortest record)
%
%   Prints the fit (NRMSE, %) and the RMS error of x and theta for each
%   pair, and plots duty, x and theta for all runs.

if nargin < 1, hwFile    = 'val_hw.mat';        end
if nargin < 2, modelFile = 'val_sim_model.mat'; end
if nargin < 3, mechFile  = 'val_sim_mech.mat';  end
files = {hwFile, modelFile, mechFile};
names = {'hardware (PLANT = 1)', 'Equations (PLANT = 2)', 'Simscape (PLANT = 3)'};
keys  = {'hw', 'model', 'mech'};

% ---- load what is there ----
R = struct('t', {}, 'x', {}, 'th', {}, 'td', {}, 'd', {}, 't0', {}, 'k', {});
for k = 1:3
    fn = files{k};
    if isempty(fn) || ~isfile(fn), continue; end
    S = load(fn, 'out');
    [t, x, th, cal] = plantSignals(S.out);
    [td, d] = getsig(S.out, 'duty');
    t0 = testStart(S.out, td, d);
    if isempty(t0), error('No test found in %s: duty is zero throughout.', fn); end
    if k == 1 && cal(find(t >= t0, 1)) < 0.5
        warning('The hardware was not calibrated when the test started.');
    end
    R(end+1) = struct('t', t, 'x', x, 'th', th, 'td', td, 'd', d, 't0', t0, 'k', k); %#ok<AGROW>
end
if numel(R) < 2
    error('Need at least two of: %s, %s, %s.', files{:});
end

% ---- common time grid, starting 0.2 s before the test ----
pre = 0.2;
if nargin < 4 || isempty(Tlen)
    Tlen = min(arrayfun(@(r) r.t(end) - r.t0, R));
end
dt = max(arrayfun(@(r) median(diff(r.t)), R));
t  = (-pre:dt:Tlen)';
i0 = find(t >= 0, 1);
for n = 1:numel(R)
    xi = interp1(R(n).t - R(n).t0, R(n).x,  t);
    R(n).xg  = xi - xi(i0);                    % x relative to the start of the test
    R(n).thg = interp1(R(n).t - R(n).t0, R(n).th, t);
end
du = interp1(R(1).td - R(1).t0, R(1).d, t, 'previous');

% ---- every available pair ----
fit = struct();
fprintf('Compared over %.1f s after TEST START.\n', Tlen);
pairs = [1 2; 1 3; 2 3];
for p = 1:size(pairs, 1)
    a = find([R.k] == pairs(p, 1));  b = find([R.k] == pairs(p, 2));
    if isempty(a) || isempty(b), continue; end
    f.x         = nrmse(R(a).xg,  R(b).xg);
    f.theta     = nrmse(R(a).thg, R(b).thg);
    f.rms_x     = rms(R(a).xg  - R(b).xg);
    f.rms_theta = rms(R(a).thg - R(b).thg);
    fit.([keys{pairs(p,1)} '_' keys{pairs(p,2)}]) = f;
    if pairs(p, 1) == 1, kind = 'sim2real'; else, kind = 'sim2sim '; end
    fprintf('%s  %-22s vs %-22s  x fit %5.1f %% (RMS %.1f mm)   theta fit %5.1f %% (RMS %.2f deg)\n', ...
        kind, names{pairs(p,1)}, names{pairs(p,2)}, f.x, 1000*f.rms_x, f.theta, f.rms_theta*180/pi);
end

% ---- plot ----
styles = {'-', '--', ':'};
figure('Name', 'sim2real / sim2sim');
subplot(3,1,1); plot(t, du, 'k'); ylabel('duty'); grid on
title(sprintf('test input (%s)', names{R(1).k}));
subplot(3,1,2); hold on
for n = 1:numel(R), plot(t, 1000*R(n).xg, styles{R(n).k}, 'LineWidth', 1.2); end
ylabel('x [mm]'); grid on; legend(names{[R.k]}, 'Location', 'best');
subplot(3,1,3); hold on
for n = 1:numel(R), plot(t, R(n).thg*180/pi, styles{R(n).k}, 'LineWidth', 1.2); end
ylabel('\theta [deg]'); grid on; xlabel('t since TEST START [s]');
end

% ---------------------------------------------------------------------
function t0 = testStart(out, td, d)
    % first sample with test status 1 (playing); else the first nonzero duty
    t0 = [];
    mon = getfield_any(out, 'mon');
    if isstruct(mon) && isfield(mon, 'test_state')
        [tm, st] = tsdata(mon.test_state);
        t0 = tm(find(st == 1, 1));
    end
    if isempty(t0), t0 = td(find(abs(d) > 0, 1)); end
end

function f = nrmse(y, yhat)
    % same measure as the System Identification Toolbox "fit"
    f = 100*(1 - norm(y - yhat)/norm(y - mean(y)));
end

function [t, x, th, cal] = plantSignals(out)
    % y is the plant bus: logged as a structure of timeseries
    y = getfield_any(out, 'y');
    [t, x]   = tsdata(y.x);
    [~, th]  = tsdata(y.theta);
    [~, cal] = tsdata(y.calibrated);
end

function v = getfield_any(out, name)
    if isa(out, 'Simulink.SimulationOutput'), v = out.get(name); else, v = out.(name); end
end

function [t, y] = tsdata(s)
    if isa(s, 'timeseries')
        t = s.Time;  y = s.Data;
    elseif isstruct(s)
        t = s.time;  y = s.signals.values;
    else
        t = s(:, 1); y = s(:, 2);
    end
    t = double(t(:));  y = double(squeeze(y));  y = y(:);
end

function [t, y] = getsig(out, name)
    [t, y] = tsdata(getfield_any(out, name));
end
