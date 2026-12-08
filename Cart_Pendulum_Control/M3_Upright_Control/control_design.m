%% CONTROL_DESIGN  Gains for the cart-pendulum model
% The model's InitFcn runs this script, so every value below reaches the
% model each time you press Run. Type in YOUR numbers where marked; re-run
% (or just press Run) after every change.
%
% Changed the InitFcn (V_s, u_dz, t_d, ...)? Press Ctrl+D (Update Diagram)
% or Run. Re-running this script alone keeps the OLD InitFcn values. The
% printout then appears in the Diagnostic Viewer: check t_d and V_SUP there.
%
% The default numbers are rough guesses, NOT the values of your hardware. The
% model compiles and runs with them, but do not expect the controllers to
% work until you replace them with your own.
%
% Milestone 2: first copy your Milestone 1 block below from your M1
% control_design.m; then design the cart loop (PD and feedforward).

g = 9.81;

%% Plant constants: set ONLY in the model's InitFcn (edit them there, not here)
% The InitFcn holds Ts, K_CART, CPR_PEND, X_SOFT and your V_s, u_dz, t_d.
% The defaults below are used only when this script runs without the InitFcn.
if ~exist('V_s', 'var')
    warning(['InitFcn values not in the workspace: default V_s, u_dz, t_d are used. ' ...
             'Press Run in the model (or Ctrl+D) first.']);
    Ts = 0.001;  CPR_PEND = 4096;  K_CART = 1/20000;  X_SOFT = 0.15;
    V_s = 24;  u_dz = [-100 100];  t_d = 0;
end
CPM   = 1/K_CART;                               % cart counts per meter
V_SUP = V_s;                                    % motor supply [V]
U_DZ  = [-abs(u_dz(1)) abs(u_dz(2))];           % dead-zone intercepts [negative positive] in duty units

%% ===== Milestone 1: YOUR identified plant (copy from your M1 control_design.m) =====
% Cart: velocity per volt, first-order lag   x_dot/V = K_V/(tau s + 1)
K_V  = 0.0360;       % [m/s per V]   <-- replace with your value
tau  = 0.0242;       % [s]           <-- replace with your value
% Pendulum: equivalent length, damping ratio, natural frequency (hanging)
L    = 0.1616;       % [m]           <-- replace with your value (L_eq)
zeta = 8.4134e-3;       % [-]           <-- replace with your value
wn   = sqrt(g/L);  % [rad/s]       <-- replace with your measured value if it differs

% Motor voltage = V_SUP * duty/1000, so the gain per unit duty is
K = K_V*V_SUP;
fprintf('plant: K_V = %.4f m/s per V (V_SUP = %.1f V, K = %.3f per unit duty), tau = %.0f ms, t_d = %.0f ms, L = %.3f m, zeta = %.3f\n', ...
        K_V, V_SUP, K, tau*1000, t_d*1000, L, zeta);

%% Sign of the pendulum encoder relative to the cart axis
% The controller uses phi = PEND_SIGN * theta_u: a positive cart acceleration makes phi decrease.
% Test: jog the cart toward +x from rest with the pendulum hanging. The tip
% of the rod lags behind the pivot. If theta goes POSITIVE first, PEND_SIGN = +1;
% if negative, PEND_SIGN = -1.
PEND_SIGN_HW   = +1;                 % <-- YOUR hardware: check with the jog test
PEND_SIGN_TWIN = +1;                 % Sim Model (Equations): fixed, do not change
if exist('PLANT', 'var') && PLANT == 2
    PEND_SIGN = PEND_SIGN_TWIN;
else
    PEND_SIGN = PEND_SIGN_HW;        % hardware, and your Simscape model, built to match the hardware
end
fprintf('PEND_SIGN = %+d\n', PEND_SIGN);

%% ===== Milestone 2: cart control (design these) =====
% duty = Kp_x (x_ref - x) + Kd_x (v_ref - xdot) + u_ff
% u_ff = Kv v_ref + Ka a_ref + Kc tanh(v_ref/VS)   (FF ON toggle: on/off)
Kp_x = 16000;      % duty per m    <-- your PD design (inner_loop_design.m)
Kd_x = 400;        % duty per m/s  <-- your PD design
Kv   = 1152.605;         % duty per m/s:   velocity feedforward     <-- derive from your cart model
Ka   = 27.893;         % duty per m/s^2: acceleration feedforward <-- derive from your cart model
Kc   = 35;         % duty: dead-zone compensation             <-- from your u_dz
VS   = 0.02;      % m/s: width of the tanh() around zero speed
VMAX = 1.0;       % m/s: limit on v_ref

%% ===== Milestone 3: pendulum control (design these) =====
% PD on the angle only:  a = +(Kp_phi phi + Kd_phi phi_dot)  (the "PD gains" block)
% (the cart accelerates toward the side the pendulum falls)
Kp_phi = 31.883;      % m/s^2 per rad      <-- your design
Kd_phi = 2.644;       % m/s^2 per rad/s    <-- your design

% Full-state feedback by pole placement  a = -K_place [x xdot phi phi_dot]'
% (read by the "Pole placement gains" block). Your steps (M3 handout):
%   1. linearize about upright: A, B of the 4-state model (Section 2)
%   2. upright_symbolic.mlx: poles, controllability, design model A0, B0 (zeta = 0)
%   3. desired poles: dominant pair from the spec + real poles in the window (Section 3)
%   4. solve k1..k4 by hand, check with K_place = place(A0, B0, p_des)
%   Use the SAME gains on PLANT = 1, 2 and 3.
K_place = [-6.56 -7.19 -45.23 -5.77]; % <-- your gains [x xdot phi phi_dot]
ALIM  = 8;           % m/s^2: acceleration command limit

%% Swing-up
A_SU = 4;            % m/s^2 pumping amplitude
SWING_MODE = 1;      % 1 energy pumping, 2 assigned rhythm at wn
kx_su = 20;  kdx_su = 5;   % soft centering during swing-up

%% Crane mode: zero-vibration input shaper for x_ref (from your wn, zeta)
wd_c = wn*sqrt(1 - zeta^2);
Kzv  = exp(-zeta*pi/sqrt(1 - zeta^2));
ZV_A = [1, Kzv]/(1 + Kzv);            % impulse amplitudes
ZV_T = [0, pi/wd_c];                  % impulse times [s]
fprintf('ZV shaper: amplitudes [%.3f %.3f], second impulse at %.3f s\n', ZV_A, ZV_T(2));

%% Sim Model (Equations) parameters not covered above
X_SW   = 0.16;            % simulated limit-switch position [m]
THETA0 = 0;             % initial pendulum angle [rad]: 0 hanging (U4 swing-up), pi - 0.1 near upright (U1, U3)

%% Bus objects: one wire out of the plant, one monitoring wire out of the controller
% Your Simscape model's output must be "Bus: PlantBus". Names must match exactly.
PlantBus = makebus({'x', 'x_dot', 'theta', 'theta_dot', 'minHit', 'maxHit', 'calibrated'});
MonBus   = makebus({'mode', 'phi', 'x_ref', 'v_ref', 'a_cmd', 'test_state', 'r', 'Kp_id', ...
                     'e', 'u_ff', 'ref_state'});   % M2: tracking error, feedforward duty, SERVO test state
disp('Gains and bus objects are in the workspace.');

function b = makebus(names)
    b = Simulink.Bus;
    for i = 1:numel(names)
        e = Simulink.BusElement;  e.Name = names{i};  e.DataType = 'double';
        b.Elements(i) = e;
    end
end
