%% PREP_SYSID_DATA  Turn a logged test into data objects for the System Identification app
% Run this after an INPUT SEQUENCE TEST, with the variable "out" in the
% workspace (or load your saved .mat first). The record is cut to the
% samples where the test played (test status = 1) and split into an
% estimation part and a validation part:
%
%   dC_est, dC_val   cart:      input V = V_s*duty/1000 [V]   output x_dot [m/s]
%   dR_est, dR_val   P loop:    input r [m]                   output x [m]     (P-position tests only)
%   dP_est, dP_val   pendulum:  input x [m]                   output theta [rad], at 100 Hz
%
% dC works for both test types: the duty is logged, so a P-position test
% also gives duty -> x_dot. dR is the closed loop X/R; its Kp_id [V/m] is
% logged in mon.
%
% In the app: Import data > Data object, once per object. Then drag the
% _est object to "Working Data" and the _val object to "Validation Data".

y   = getfield_any(out, 'y');
mon = getfield_any(out, 'mon');
[t, x]    = tsdata(y.x);
[~, xdot] = tsdata(y.x_dot);
[~, th]   = tsdata(y.theta);
[td, duty] = tsdata(getfield_any(out, 'duty'));
duty = onGrid(td, duty, t);
Ts = median(diff(t));
SPLIT = 0.6;                              % first 60% estimates, last 40% validates

% ---- cut to the test ----
if isfield(mon, 'test_state')
    [tm, st] = tsdata(mon.test_state);
    on = onGrid(tm, st, t) == 1;
    if ~any(on), error('No test found: the test status never reached 1 (playing).'); end
    idx = find(on, 1):find(on, 1, 'last');
    [tr, r]  = tsdata(mon.r);       r  = onGrid(tr, r, t);
    [tk, kp] = tsdata(mon.Kp_id);   kp = onGrid(tk, kp, t);
else
    idx = 1:numel(t);  r = zeros(size(t));  kp = zeros(size(t));
end
t = t(idx) - t(idx(1));  x = x(idx);  xdot = xdot(idx);  th = th(idx);
duty = duty(idx);  r = r(idx);  kp = kp(idx);
isP = any(r ~= 0);

% ---- cart: duty -> x_dot ----
if ~exist('V_s', 'var'), V_s = 24; end    % supply [V]: the InitFcn sets your measured value
dC = iddata(xdot, V_s*duty/1000, Ts, 'InputName', 'V', 'OutputName', 'x_dot', ...
            'InputUnit', 'V', 'OutputUnit', 'm/s');
n  = floor(SPLIT * size(dC, 1));
dC_est = dC(1:n);      dC_est.Name = 'cart_est';
dC_val = dC(n+1:end);  dC_val.Name = 'cart_val';

% ---- P loop: r -> x ----
if isP
    dR = iddata(x, r, Ts, 'InputName', 'r', 'OutputName', 'x', 'InputUnit', 'm', 'OutputUnit', 'm');
    dR_est = dR(1:n);      dR_est.Name = sprintf('ploop_Kp%.0f_est', kp(1));
    dR_val = dR(n+1:end);  dR_val.Name = sprintf('ploop_Kp%.0f_val', kp(1));
end

% ---- pendulum: smooth and decimate to 100 Hz ----
% The pendulum responds to cart ACCELERATION, so the model differentiates x
% twice. At 1 kHz the encoder steps would dominate that; 100 Hz is plenty
% for a pendulum that swings at about 1 Hz.
nd  = max(1, round(0.01/Ts));
xs  = movmean(x, nd);   ths = movmean(th, nd);   k = 1:nd:numel(t);
dP  = iddata(ths(k), xs(k), Ts*nd, 'InputName', 'x', 'OutputName', 'theta', ...
             'InputUnit', 'm', 'OutputUnit', 'rad');
nP  = floor(SPLIT * size(dP, 1));
dP_est = dP(1:nP);      dP_est.Name = 'pend_est';
dP_val = dP(nP+1:end);  dP_val.Name = 'pend_val';

% ---- checks a good data set should pass ----
fprintf('Ts = %.4f s, %.1f s of test data\n', Ts, t(end));
fprintf('cart travel     %+.3f .. %+.3f m\n', min(x), max(x));
fprintf('pendulum swing  %+.1f .. %+.1f deg', min(th)*180/pi, max(th)*180/pi);
if max(abs(th)) > 0.6, fprintf('   <-- above 35 deg: lower the amplitude and repeat'); end
fprintf('\npeak duty       %.0f', max(abs(duty)));
if max(abs(duty)) >= 1000, fprintf('   <-- saturated: lower the amplitude (or Kp_id x step)'); end
fprintf('\n');
if isP
    fprintf('P-position test, Kp_id = %.0f V/m. Created dC_*, dR_*, dP_*.\n', kp(1));
else
    fprintf('Duty test. Created dC_*, dP_*.\n');
end
fprintf('Now run:  systemIdentification\n');

figure('Name', 'Identification data');
ax(1) = subplot(4,1,1); plot(t, V_s*duty/1000);  ylabel('V [V]');        grid on
ax(2) = subplot(4,1,2); plot(t, x); hold on
if isP, plot(t, r, '--'); legend('x', 'r', 'Location', 'best'); end
ylabel('x [m]'); grid on
ax(3) = subplot(4,1,3); plot(t, xdot);           ylabel('x_{dot} [m/s]'); grid on
ax(4) = subplot(4,1,4); plot(t, th*180/pi);      ylabel('\theta [deg]'); grid on
xlabel('t since TEST START [s]');
linkaxes(ax, 'x');

%% helpers
function v = onGrid(ts, vs, t)
    % hold a logged signal onto the time grid t (a constant logs one sample)
    if numel(ts) == 1, v = vs*ones(size(t)); else, v = interp1(ts, vs, t, 'previous', 'extrap'); end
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
