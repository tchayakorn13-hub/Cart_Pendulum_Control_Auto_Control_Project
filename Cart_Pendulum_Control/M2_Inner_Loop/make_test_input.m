%% MAKE_TEST_INPUT  Template for your own identification input (script).
% Run this script (Run button, or type make_test_input) BEFORE you run the
% model. It creates test_seq in the workspace: a column vector, one value
% per sample Ts, for the INPUT SEQUENCE TEST START button. The InitFcn
% keeps a test_seq that is already in the workspace.
%
% Set TEST TYPE on the dashboard to match what you build:
%   Duty        test_seq is the duty (-1000..1000)
%   P-position  test_seq is a position reference [m], relative to where
%               the cart is when you press TEST START; the player applies
%               duty = 1000*Kp_id*(r - x)/V_s, Kp_id [V/m] from the slider.
%
% Rules
% - The test aborts (status 3, duty 0) if |x| exceeds X_SOFT.
% - Duty: plan for the cart to return near its start (e.g. doublets).
% - P-position: keep Kp_id*(step size) below V_s, or the duty saturates.
% - P-position: a test_seq reaching beyond X_SOFT is refused (status 3).
% - Start and end with zeros so the logs show the cart at rest.

if ~exist('Ts', 'var'), Ts = 0.001; end      % sample time [s]; the InitFcn sets it too

% ---- your design here: build test_seq as a column vector ------------
% Example (replace): 1 s rest, a 0.1 m reference step held for 2 s, back.
test_seq = [zeros(round(1/Ts), 1); 0.1*ones(round(2/Ts), 1); zeros(round(2/Ts), 1)];
% ----------------------------------------------------------------------

test_seq = test_seq(:);
fprintf('test_seq: %d samples, %.1f s, min %.3g, max %.3g\n', ...
        numel(test_seq), numel(test_seq)*Ts, min(test_seq), max(test_seq));
if max(abs(test_seq)) > 1
    fprintf('  values above 1: this is a Duty sequence. Set TEST TYPE = Duty.\n');
else
    fprintf('  values within 1: a P-position sequence [m]? Set TEST TYPE = P-position.\n');
end
