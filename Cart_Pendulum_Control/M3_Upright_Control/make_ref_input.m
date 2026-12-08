%% MAKE_REF_INPUT  Reference profile for the SERVO tests (script).
% Run this script BEFORE you run the model. It creates ref_seq in the
% workspace: an N x 3 array [x v a], one row per sample Ts, x relative to
% where the cart is held when you press SERVO START. The InitFcn keeps a
% ref_seq that is already in the workspace.
%
%   'step'     x jumps by D and back, v = a = 0             FF off/on, pendulum ATTACHED
%              (u_ff = 0 here: both runs should match)
%   'swingup'  square-wave acceleration +-A_SW at your pendulum frequency
%              wn, N_CYC cycles: the cart motion of a swing-up  FF off/on, pendulum ATTACHED
%   'crane'    out by D_CRANE and back, trapezoid in x, v, a;
%              ZV-shaped from your wn, zeta if SHAPE = true      FF on, pendulum ATTACHED
% Every profile ends where it started. The player refuses a profile that
% leaves X_SOFT or exceeds VMAX (status 3).

if ~exist('Ts', 'var'), Ts = 0.001; end                % sample time [s]; the InitFcn sets it too
if ~exist('wn', 'var') || ~exist('zeta', 'var')
    evalc('control_design');                           % your wn, zeta (Milestone 1)
end

% ---- your test here ---------------------------------------------------
REF_TYPE = 'swingup';    % 'step', 'swingup' or 'crane'
D        = 0.05;         % step: size [m] (+x toward MAX)
A_SW     = 2.5;          % swingup: acceleration amplitude [m/s^2]
N_CYC    = 4;            % swingup: cycles at the pendulum frequency wn
D_CRANE  = 0.10;         % crane: move [m]
SHAPE    = true;         % crane: ZV input shaper on (true) or off (false)
V_CRUISE = 0.30;         % crane and swingup lead-in: cruise speed [m/s]
A_MAX    = 0.5;          % crane and swingup lead-in: acceleration [m/s^2]
T_REST   = 0.5;          % rest before the move [s]
T_HOLD   = 2.0;          % hold after each move [s]
% ------------------------------------------------------------------------

ref_seq = build_ref(REF_TYPE, D, A_SW, N_CYC, D_CRANE, SHAPE, V_CRUISE, A_MAX, ...
                    T_REST, T_HOLD, wn, zeta, Ts);
fprintf('ref_seq (%s): %.1f s, x %.3f..%.3f m, |v| <= %.2f m/s, |a| <= %.2f m/s^2\n', ...
        REF_TYPE, size(ref_seq,1)*Ts, min(ref_seq(:,1)), max(ref_seq(:,1)), ...
        max(abs(ref_seq(:,2))), max(abs(ref_seq(:,3))));
if exist('Kv', 'var') && exist('Ka', 'var')
    fprintf('feedforward peak |Kv v + Ka a| = %.0f duty (limit 1000)\n', ...
            max(abs(Kv*ref_seq(:,2) + Ka*ref_seq(:,3))));
end

% ========================================================================
function r = build_ref(type, D, A_SW, N_CYC, D_CRANE, SHAPE, V_CRUISE, A_MAX, T_REST, T_HOLD, wn, zeta, Ts)
nR = round(T_REST/Ts);  nH = round(T_HOLD/Ts);
switch type
    case 'step'
        x = [zeros(nR,1); D*ones(nH,1); zeros(nH,1)];
        r = [x, zeros(numel(x), 2)];
    case 'swingup'
        % Bang-bang acceleration at the pendulum frequency, as in energy
        % pumping. A slow lead-in moves to -X0; a quarter period q at +A
        % reaches the centre at speed A q; then 2q segments alternate, so
        % x stays within +-X0. A last q stops the cart; a slow move returns.
        q  = pi/(2*wn);  nq = round(q/Ts);  X0 = A_SW*q^2/2;
        a  = A_SW*ones(nq, 1);
        sg = -1;
        for k = 1:2*N_CYC - 1
            a = [a; sg*A_SW*ones(2*nq, 1)];  sg = -sg; %#ok<AGROW>
        end
        a  = [zeros(nR,1); move(-X0, V_CRUISE, A_MAX, Ts); zeros(round(0.2/Ts),1); a; A_SW*ones(nq,1)];
        xe = endpos(a, Ts);
        a  = [a; zeros(round(0.2/Ts),1); move(-xe, V_CRUISE, A_MAX, Ts); zeros(nH,1)];
        r  = integrate(a, Ts);
    case 'crane'
        a1 = move(D_CRANE, V_CRUISE, A_MAX, Ts);
        a  = [zeros(nR,1); a1; zeros(nH,1); -a1; zeros(nH,1)];
        if SHAPE                                  % ZV shaper: two impulses, half a damped period apart
            wd = wn*sqrt(1 - zeta^2);
            Kz = exp(-zeta*pi/sqrt(1 - zeta^2));
            n2 = round(pi/wd/Ts);
            a  = ([a; zeros(n2,1)] + Kz*[zeros(n2,1); a])/(1 + Kz);
        end
        r = integrate(a, Ts);
    otherwise
        error('REF_TYPE must be ''step'', ''swingup'' or ''crane''.');
end
end

function a = move(D, V, A, Ts)
% acceleration samples of a trapezoid move of length D (triangle if short)
ta = V/A;
if A*ta^2 > abs(D), ta = sqrt(abs(D)/A); tc = 0; else, tc = (abs(D) - A*ta^2)/V; end
na = round(ta/Ts);  nc = round(tc/Ts);
a = sign(D)*A*[ones(na,1); zeros(nc,1); -ones(na,1)];
end

function r = integrate(a, Ts)
v = cumsum(a)*Ts;                                 % same Euler steps as the player
x = cumsum(v)*Ts;
r = [x, v, a];
end

function xe = endpos(a, Ts)
r = integrate(a, Ts);  xe = r(end, 1);
end
