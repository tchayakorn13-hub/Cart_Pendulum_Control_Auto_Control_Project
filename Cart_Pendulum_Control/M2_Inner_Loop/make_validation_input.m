function test_seq = make_validation_input(A, Ts)
% MAKE_VALIDATION_INPUT  Fixed duty sequence for the Milestone 1 sim2real check.
%   test_seq = make_validation_input(A, Ts) returns a column vector, one duty
%   value per sample, for the test_player block (TEST TYPE = Duty). Run it
%   before the model so test_seq is in the workspace. Apply the SAME
%   test_seq to the hardware (PLANT = 1), the Sim Model (Equations) (PLANT = 2)
%   and your Simscape model (PLANT = 3), then run compare_sim2real.
%
%   A   base duty amplitude (default 250). It must clear your dead zone.
%   Ts  sample time [s] (default 0.001)
%
%   The sequence is a train of doublets (+a for w, then -a for w), so the
%   cart returns near mid-rail after each one. Amplitudes and widths vary;
%   the pauses let the pendulum swing freely. Check the first run: if the
%   cart moves more than about 8 cm per doublet, lower A.

if nargin < 1 || isempty(A),  A  = 250;   end
if nargin < 2 || isempty(Ts), Ts = 0.001; end

%        scale  width[s]  pause[s]
plan = [ 1.0    0.25      2.5
        -1.0    0.25      2.5
         0.6    0.40      2.5
        -0.6    0.40      2.5
         1.4    0.15      2.5
        -1.4    0.15      3.0 ];

test_seq = [];
for k = 1:size(plan, 1)
    a  = plan(k, 1) * A;
    nW = round(plan(k, 2) / Ts);
    nP = round(plan(k, 3) / Ts);
    test_seq = [test_seq; a*ones(nW, 1); -a*ones(nW, 1); zeros(nP, 1)]; %#ok<AGROW>
end
test_seq = max(min(test_seq, 1000), -1000);
fprintf('test_seq: %.1f s, peak duty %.0f. TEST TYPE = Duty; press TEST START after calibrating.\n', ...
        numel(test_seq)*Ts, max(abs(test_seq)));
fprintf('Stop the run once the test status is 2. Same test_seq for PLANT = 1, 2 and 3.\n');
end
