%% INNER_LOOP_DESIGN  Cart PD design by root locus or frequency response (script).
% Press Run in the model once first (or Update Diagram, Ctrl+D): its
% InitFcn sets V_s, u_dz and t_d and runs control_design, so K_V, tau
% are your Milestone 1 values. Choose the PD zero and gain below, check
% the printed numbers against the spec, then type Kp_x and Kd_x into
% control_design.m.
%
% Step test (v_ref = 0):  duty = Kp_x (x_ref - x) - Kd_x xdot,  V = (V_SUP/1000) duty
%   characteristic equation  1 + Kd_x (s + z) (V_SUP/1000) P(s) = 0,   z = Kp_x/Kd_x
% Root locus: gain Kd_x, Pade approximation of the delay.
% Bode: exact delay; read the margins of Kd_x (s + z) (V_SUP/1000) P(s).

if ~exist('V_s', 'var')                          % set only by the InitFcn
    warning(['InitFcn values not in the workspace: t_d = 0 and V_SUP = 24 V are used. ' ...
             'Press Run in the model (or Ctrl+D) first.']);
end
control_design;                                  % your K_V, tau, V_SUP, t_d (re-read every run)

% ---- your design here --------------------------------------------------
s  = tf('s');
P  = K_V/(s*(tau*s + 1));   % plant X(s)/V(s), no delay, dead zone left out (check: your derivation)
METHOD = 'rlocus';    % 'rlocus' or 'bode'
z      = 40;          % PD zero [1/s]                <-- your choice
Kd     = 400;          % Kd_x [duty per m/s]          <-- from your locus or Bode plot
% -------------------------------------------------------------------------

Pd = (V_SUP/1000)*P;  Pd.InputDelay = t_d;      % duty -> x, exact delay
Pp = (V_SUP/1000)*P;
if t_d > 0, [np, dp] = pade(t_d, 1);  Pp = Pp*tf(np, dp); end  % Pade delay

switch METHOD
    case 'rlocus'
        figure('Name', 'root locus');  rlocus((s + z)*Pp);  sgrid;
        title(sprintf('PD zero at -%g; gain = K_{d,x} (click the locus for a data tip)', z));
    case 'bode'
        figure('Name', 'Bode');  margin(Kd*(s + z)*Pd);  grid on
    otherwise
        error('METHOD must be ''rlocus'' or ''bode''.');
end

Kp = z*Kd;  C = Kp + Kd*s;
[Gm, Pm, ~, Wcp] = margin(C*Pd);
T = Kp*feedback(Pp, C);                         % X/X_ref in the step test
info = stepinfo(T, 'SettlingTimeThreshold', 0.02);
fprintf('Kp_x = %.0f duty/m,  Kd_x = %.0f duty/(m/s)\n', Kp, Kd);
fprintf('crossover %.2f rad/s, PM %.1f deg, GM %.1f dB  (t_d = %.0f ms)\n', Wcp, Pm, 20*log10(Gm), 1000*t_d);
fprintf('predicted 5 cm step: %%OS %.1f %%, Ts(2%%) %.2f s; closed-loop poles %s\n', ...
        info.Overshoot, info.SettlingTime, mat2str(pole(T), 3));
fprintf('duty at the jump of a 5 cm step: %.0f (limit 1000)\n', 0.05*Kp);
figure('Name', 'predicted step');  step(0.05*T, 1.5);  grid on;  ylabel('x [m]');
