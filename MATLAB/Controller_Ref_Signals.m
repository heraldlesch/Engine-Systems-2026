%% Controller Reference Signals
%% INFO

% in the following there are different inputs to use for optimization etc

% IMPORTANT (From Workspace block settings):
%   - "Interpolate data"             -> CHECKED  (needed for the ramps)
%   - "Form output after final data" -> Holding final value
% Steps are made with two rows that have the SAME time stamp
% (value before / value after).

% all the following inputs have been adjusted to this

%% SELECTION

input_version = 'testbench1'; % 'testbench1' or 'previous' or 'impossible' or 'easy'

t_settle = 10;   % [s] settling time added at the beginning (excluded from cost)


%% similar to controller testbench session 1 inputs
if strcmp(input_version, 'testbench1')
    rpm2rad = pi/30;          % [rpm] -> [rad/s]

    % sim time
    tEnd = 120;

    % --- reference speed, defined in rpm like on the testbench ---
    %            t [s]   n [rpm]
    n_ref_rpm = [  0     1000;
        29     1000;     % step up ...
        29     1500;     % ... to 1500 rpm
        59     1500;     % start of ramp down
        69      750;     % end of ramp down (10 s ramp)
        89      750;     % start of fast ramp up
        92     2000;     % end of ramp up (3 s ramp)
        99     2000;     % start of ramp down
        109     1200;     % end of ramp down (10 s ramp)
        tEnd    1200];

    ref.omega = [n_ref_rpm(:,1), n_ref_rpm(:,2)*rpm2rad];   % [s, rad/s]

    % --- load on/off [s, 0/1] ---
    ref.load = [  0   0;
        10   0;
        10   1;     % load on  @ 1000 rpm
        20   1;
        20   0;     % load off @ 1000 rpm
        40   0;
        40   1;     % load on  @ 1500 rpm
        50   1;
        50   0;     % load off @ 1500 rpm
        tEnd   0];
end
%% old input used for optimization leading up to testbench session 1
if strcmp(input_version, 'previous')
    % sim time (also used in subsequent sims in optimization)
    tEnd = 100;
    % --- MEDIUM obstacle course (used for optimization) ---
    % full reference range, load only switched at speeds >= 110 rad/s
    % reference speed [s, rad/s]
    ref.omega = [ 0.00*tEnd   130;     % start at nominal
        0.15*tEnd   130;
        0.15*tEnd   200;     % big step up (max speed)
        0.30*tEnd   200;
        0.30*tEnd   160;     % step down WITH load on
        0.45*tEnd   160;
        0.45*tEnd   110;     % step down
        0.60*tEnd   110;
        0.60*tEnd    80;     % low speed, NO load
        0.75*tEnd    80;
        0.75*tEnd   120;     % step up, load comes on during transient
        0.88*tEnd   120;
        0.88*tEnd   130];    % back to nominal
    % load on/off [s, 0/1]
    ref.load  = [ 0.00*tEnd   0;
        0.06*tEnd   0;
        0.06*tEnd   1;       % load on  @ 130
        0.11*tEnd   1;
        0.11*tEnd   0;       % load off @ 130
        0.22*tEnd   0;
        0.22*tEnd   1;       % load on  @ 200
        0.34*tEnd   1;
        0.34*tEnd   0;       % load off @ 160 (after step down under load)
        0.50*tEnd   0;
        0.50*tEnd   1;       % load on  @ 110 (lowest load speed)
        0.56*tEnd   1;
        0.56*tEnd   0;       % load off @ 110
        0.78*tEnd   0;
        0.78*tEnd   1;       % load on during step transient to 120
        0.84*tEnd   1;
        0.84*tEnd   0;       % load off @ 120
        0.93*tEnd   0;
        0.93*tEnd   1];      % load on  @ 130
end
%% Impossible worst case input with load on at 70 rad/s
% --- HARD obstacle course (worst case check, model stalls for most controllers) ---
if strcmp(input_version, 'impossible')
    ref.omega = [ 0.00*tEnd   130;     % start at nominal
        0.18*tEnd   130;
        0.18*tEnd   200;     % big step up (max speed)
        0.32*tEnd   200;
        0.32*tEnd   150;     % step down WITH load on
        0.46*tEnd   150;
        0.46*tEnd    90;     % step down
        0.58*tEnd    90;
        0.58*tEnd    70;     % step down to min speed WITH load on
        0.80*tEnd    70;
        0.80*tEnd   110;     % step up WITH load on
        0.90*tEnd   110;
        0.90*tEnd   130];    % back to nominal
    ref.load  = [ 0.000*tEnd   0;
        0.060*tEnd   0;
        0.060*tEnd   1;      % load on  @ 130 (reference case)
        0.120*tEnd   1;
        0.120*tEnd   0;      % load off @ 130
        0.260*tEnd   0;
        0.260*tEnd   1;      % load on  @ 200 (smallest load torque)
        0.400*tEnd   1;
        0.400*tEnd   0;      % load off @ 150
        0.520*tEnd   0;
        0.520*tEnd   1;      % load on  @ 90
        0.660*tEnd   1;
        0.660*tEnd   0;      % load off @ 70  (overshoot test)
        0.720*tEnd   0;
        0.720*tEnd   1;      % load on  @ 70  (WORST CASE)
        0.815*tEnd   1;
        0.815*tEnd   0;      % load off during step transient to 110
        0.940*tEnd   0;
        0.940*tEnd   1];     % load on  @ 130
end
%% EASY obstacle course (first tests)
if strcmp(input_version, 'easy')
    ref.omega = [ 0*tEnd 130; 0.25*tEnd 130; 0.25*tEnd  85; 0.5*tEnd  85; 0.5*tEnd 160; 0.75*tEnd 160; 0.75*tEnd 130];
    ref.load  = [ 0*tEnd   0; 0.10*tEnd   0; 0.10*tEnd   1; 0.37*tEnd  1; 0.37*tEnd  0; 0.75*tEnd   0; 0.75*tEnd   1];
end

%% AT THE END PASS INPUTS INTO OPTIONS STRUCT

% ADD SETTLING TIME AT THE BEGINNING
% hold the initial values of ref and load for t_settle seconds,
% then run the selected profile shifted by t_settle
ref.omega = [0, ref.omega(1,2); ref.omega(:,1) + t_settle, ref.omega(:,2)];
ref.load  = [0, ref.load(1,2); ref.load(:,1)  + t_settle, ref.load(:,2)];
tEnd = tEnd + t_settle;

options.ref      = ref;        % passed into the optimization automatically via options
options.t_settle = t_settle;