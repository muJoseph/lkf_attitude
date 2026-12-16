close all;
clc;

%% Brief
% Processing script for QSPICE schematic lkf_attitude.qsch simulation
% output

%% User Params

% min number of samples that are dropped from start of
% NIS waveforms to mitigate affect on measurements from undefined data
nis_sample_drop_min = 200; 

% averaging window in *filter* samples (after decimation)
W = 100;  

% If true, will add the piecewise plot of the quiet/disturbed period means
% to the single-axis NIS subplots for pitch and roll
plot_nis_mean_piecewise = false;

% Firmware one-sided gate on a single sample (lkf_attitude.c GATE_ACCEL_D2_THRESH).
alpha_gate   = 0.001;                   % 0.1% false-reject among good samples

save_no_accel_gate_waveform = false;

%% Anonymous functions
% Toolbox-free chi-square CDF / inverse (same helpers as the sandbox)
chi2cdf_ = @(x,k) gammainc(x/2, k/2);       %#ok<NASGU>
chi2inv_ = @(p,k) 2*gammaincinv(p, k/2);

%% Read QSPICE Sim Output Data

% Prefer the local data/ copy, then the QSPICE sim folder export.
this_dir = fileparts(mfilename('fullpath'));
cand = {
    fullfile(this_dir, 'data', 'lkf_attitude_output.csv')
    fullfile(this_dir, '..', '..', 'sim', 'kalman', 'lkf_attitude_output.csv')
    'lkf_attitude_output.csv'
};
csv_path = '';
for i = 1:numel(cand)
    if exist(cand{i}, 'file'), csv_path = cand{i}; break; end
end
if isempty(csv_path)
    error('plot_lkf_qspice_sim_out:noCsv', 'lkf_attitude_output.csv not found');
end

fprintf('Reading %s\n', csv_path);

warning('off', 'all');      % Suppress column header warning
% Read CSV
T = readtable(csv_path);
warning('on', 'all'); 

%% Parse Sim Data

t = T.Time;                                 % time (sec)
clk = T.V_clk_;                             % Clock signal, LKF in schematic is run on rising edge of clock
phi_roll = T.V_phi_roll_;                   % LKF phi/roll estimation (deg)
phi_roll_var = T.V_phi_var_;                % LKF phi/roll estimation variance (deg^2)
theta_pitch = T.V_theta_pitch_;             % LKF theta/pitch estimation (deg)
theta_pitch_var = T.V_theta_var_;           % LKF theta/pitch estimation variance (deg^2)
pitch_truth = T.V_pitch_truth_;             % True pitch angle (deg)
roll_truth = T.V_roll_truth_;               % True roll angle (deg)
nis_roll = T.V_nis_roll_;                   % LKF Normalised Innovation Squared (d^2) of roll angle
nis_pitch = T.V_nis_pitch_;                 % LKF Normalised Innovation Squared (d^2) of picth angle
disturb_active = T.V_disturb_active_;       % When high (true), disturbance (e.g. gust) is being applied to IMU

% IMU Accel data (g)
ax = T.V_ax_;
ay = T.V_ay_;
az = T.V_az_;

% IMU Gyro data (deg/s)
gx = T.V_gx_;
gy = T.V_gy_;
gz = T.V_gz_;


% Save the no gate phi roll estimation
if save_no_accel_gate_waveform == true
    save('no_accel_gate.mat', 'phi_roll', 'theta_pitch');
else
    no_accel_gate = load('no_accel_gate.mat');
    phi_roll_no_gate = no_accel_gate.phi_roll;
    theta_pitch_no_gate = no_accel_gate.theta_pitch;
end


%% Process Disturbance Active Signal

% Get the timestamps of the rising and falling edges of the disturbance
% active signal
disturb_active_dig   = disturb_active >= 0.5;  % "Digitize" disturb_active_dig
d_active_re = [false; disturb_active_dig(2:end) & ~disturb_active_dig(1:end-1)];    % Rising edges of disturb_active_dig
d_active_fe = [false; ~disturb_active_dig(2:end) & disturb_active_dig(1:end-1)];    % Falling edges of disturb_active_dig
t_d_active_re = t(d_active_re);                                 % Extract time stamps where a rising edge occurs
t_d_active_fe = t(d_active_fe);                                 % Extract time stamps where a falling edge occurs

if length(t_d_active_re) ~= length(t_d_active_fe)
    warning("Disturbance active signal: rising and falling edge count mismatch");
end

%% Compute Error of LKF State Estimation

roll_err = phi_roll - roll_truth;                           % Sample-to-sample roll angle error
roll_rmse  = rmse(phi_roll, roll_truth);                    % RMSE of roll angle across simulation
pitch_err = theta_pitch - pitch_truth;                      % Sample-to-sample pitch angle error
pitch_rmse = rmse(theta_pitch, pitch_truth);                % RMSE of pitch angle across simulation

roll_err_no_gate = phi_roll_no_gate - roll_truth;           % Sample-to-sample roll angle error (no gate)
roll_rmse_no_gate  = rmse(phi_roll_no_gate, roll_truth);    % RMSE of roll angle across simulation (no gate)

pitch_err_no_gate = theta_pitch_no_gate - pitch_truth;           % Sample-to-sample pitch angle error (no gate)
pitch_rmse_no_gate  = rmse(theta_pitch_no_gate, pitch_truth);    % RMSE of pitch angle across simulation (no gate)

%% Decimate to one sample per filter update
% QSPICE exports exports a "continous" signal. The LKF is only run
% on the rising edge of the clock signal. Therefore the "continous",
% exported NIS signal is sampled (decimated) at only the rising edge of
% clock, giving a better representation of the LKF's NIS values in an
% actual system
clk_hi   = clk >= 0.5;                                      % "Digitize" the clock
clk_rise = [false; clk_hi(2:end) & ~clk_hi(1:end-1)];       % Rising edge signal: only true at rising edges of clk_hi
t_u          = t(clk_rise);                                 % Extract time stamps where a rising edge occurs

n_samples = length(t);
% Compute the frequency of the clock signal based on period between rising
% edges
f_clk_lkf = round(1/mean(diff(t_u)));
fprintf("####### QSPICE Sim parameters ######\n");
fprintf("Num samples: %d\n",n_samples);
fprintf("LKF Clock Frequency: %d Hz\n",f_clk_lkf);

nis_roll_u   = nis_roll(clk_rise);
nis_pitch_u  = nis_pitch(clk_rise);

% Drop the startup stretch where R is still 0 (huge / undefined NIS).
n_drop = min(nis_sample_drop_min, max(0, numel(t_u) - 1));
% Discard samples
t_u         = t_u(n_drop+1:end);
nis_roll_u  = nis_roll_u(n_drop+1:end);
nis_pitch_u = nis_pitch_u(n_drop+1:end);

% Compute summed NIS of pitch and roll
d2_sum    = nis_roll_u + nis_pitch_u;

%% NIS consistency bounds (moving-average plot) vs firmware outlier gate
%
% These answer different questions and must not share the same alpha:
%
% 1) Consistency (this section): "Does the W-sample average NIS look healthy?"
%    - Two-sided band on movmean(d^2), alpha = 0.05 -> 95% envelope.
%    - Averaging makes the plot readable; two-sided catches mean too high OR too low.
%    - Do NOT change this to 0.1 (or 0.001) to "match firmware" -- different test.
%
% 2) Outlier gate (below / separate figure): "Would firmware reject this sample?"
%    - One-sided test on raw per-sample d^2, matching lkf_attitude.c GATE_ACCEL_D2_THRESH.
%    - alpha_gate = 0.001 -> chi2inv(1-0.001, 1) ~= 10.83 (0.1% false-reject, not 10%).

% Pins are per-axis d^2, so each is chi-square with k = 1 (mean 1), not k = 2.
% For a 2-dof check, sum the axes: d2 = nis_roll + nis_pitch.
k_axis = 1;           % dof per plotted NIS
k_sum  = 2;           % dof of roll + pitch sum
alpha  = 0.05;        % 95% two-sided band on the W-sample average (consistency only)

% Compute NIS bounds for pitch and roll d2 plotted seperately
mean_axis = k_axis;
lo_axis   = chi2inv_(alpha/2,     W*k_axis) / W;
hi_axis   = chi2inv_(1-alpha/2,   W*k_axis) / W;

% Compute NIS bounds for pitch and roll d2 sum plot
mean_sum  = k_sum;
lo_sum    = chi2inv_(alpha/2,     W*k_sum) / W;
hi_sum    = chi2inv_(1-alpha/2,   W*k_sum) / W;

fprintf("####### LKF Consistency Check Params ######\n");
fprintf("Discarding first %d sample(s) for NIS computation\n",n_drop);
fprintf("NIS Plot Moving Average Window Length: %d\n", W);
fprintf("Consistency band: two-sided alpha=%.3f (keep; not the firmware gate)\n", alpha);

%% Plot Chi-Squared Distrubutions

N = 1e5;    % Sample set size

% Plot test chi-squared distribution with k=1 and alpha=alpha_gate
plot_chi_squared_distributions(N,1,alpha_gate);
% Plot test chi-squared distribution with k=2 and alpha=alpha_gate
plot_chi_squared_distributions(N,2,alpha_gate);

%% Plot QSPICE Sim Output
figure('Name', 'lkf_attitude QSPICE output');

% Plot the actual pitch and roll angles
subplot(5,1,1);
plot(t, roll_truth); hold on;
plot(t, pitch_truth);
legend('roll truth', 'pitch truth');
ylabel('angle (deg)');
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

subplot(5,1,2);
plot(t, phi_roll); hold on;
plot(t, theta_pitch);
legend('roll est', 'pitch est');
ylabel('angle (deg)');
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

subplot(5,1,3);
plot(t, ax); hold on;
plot(t, ay);
plot(t, az);
legend('x', 'y', 'z');
ylabel('accel (g)');
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

% Moving-average NIS on the decimated filter-rate series
if W > 1
    nis_roll_plt  = movmean(nis_roll_u,  W);
    nis_pitch_plt = movmean(nis_pitch_u, W);
    d2_sum_plt    = movmean(d2_sum,      W);
else
    nis_roll_plt  = nis_roll_u;
    nis_pitch_plt = nis_pitch_u;
    d2_sum_plt    = d2_sum;
end

% Zoom y-limits to the consistency band (+ margin). Gust spikes still draw
% off-scale; that is intentional so the band stays readable.
y_lo_axis = 0;
y_hi_axis = max(hi_axis * 3, 6);
y_lo_sum  = 0;
y_hi_sum  = max(hi_sum * 3, 8);

% Consistency view: averaged NIS vs two-sided 95% band (not the firmware gate).
subplot(5,1,4);
plot(t_u, nis_roll_plt); hold on;
plot(t_u, nis_pitch_plt);
yline(mean_axis, 'g', 'LineWidth', 1.5);
yline(lo_axis, 'r--');
yline(hi_axis, 'r--');
legend('roll', 'pitch', 'E[d^2]=1', '95% lo', '95% hi');
ylabel('NIS / axis');
title('Consistency: moving-avg NIS (two-sided 95% band; gust spikes clip above)');
grid on;
ylim([y_lo_axis, y_hi_axis]);

subplot(5,1,5);
plot(t_u, d2_sum_plt); hold on;
yline(mean_sum, 'g', 'LineWidth', 1.5);
yline(lo_sum, 'r--');
yline(hi_sum, 'r--');
legend('roll+pitch', 'E[d^2]=2', '95% lo', '95% hi');
ylabel('NIS sum');
xlabel('time (s)');
grid on;
ylim([y_lo_sum, y_hi_sum]);

%% Outlier gate view: raw per-sample d^2 vs lkf_attitude driver one-sided threshold

gate_d2_thresh = chi2inv_(1 - alpha_gate, k_axis); % ~10.83 for k=1

% Per-sample reject flags (same verdict as gate_apply_axis when accel_gate is on)
reject_roll  = nis_roll_u  > gate_d2_thresh;
reject_pitch = nis_pitch_u > gate_d2_thresh;

%% NIS means: each quiet window and each disturbance-active window
% Align disturb flag to the same filter-update grid as t_u / nis_*_u (after n_drop).
disturb_u = disturb_active_dig(clk_rise);
disturb_u = disturb_u(n_drop+1:end);

n_active = min(numel(t_d_active_re), numel(t_d_active_fe));
% Quiet segments = before first pulse, between pulses, after last pulse
% (n_active pulses => n_active+1 quiet periods; e.g. 3 gusts => 4 quiet windows).
n_quiet = n_active + 1;

% Time bounds for each quiet period. Active uses closed [re, fe], so quiet
% uses the open gaps outside those intervals.
quiet_lo = zeros(n_quiet, 1);
quiet_hi = zeros(n_quiet, 1);
if n_active == 0
    quiet_lo(1) = t_u(1);
    quiet_hi(1) = t_u(end);
else
    quiet_lo(1) = t_u(1);
    quiet_hi(1) = t_d_active_re(1);          % before first rising edge
    for k = 2:n_active
        quiet_lo(k) = t_d_active_fe(k-1);    % after previous falling edge
        quiet_hi(k) = t_d_active_re(k);      % before next rising edge
    end
    quiet_lo(n_quiet) = t_d_active_fe(n_active);
    quiet_hi(n_quiet) = t_u(end);            % after last falling edge
end

d_quiet_period_nis_roll_means  = nan(n_quiet, 1);
d_quiet_period_nis_pitch_means = nan(n_quiet, 1);
for k = 1:n_quiet
    % Keep re/fe samples in the active mean: quiet is exclusive of those edges.
    if k == 1
        quiet_k = (t_u >= quiet_lo(k)) & (t_u < quiet_hi(k));
    elseif k == n_quiet
        quiet_k = (t_u > quiet_lo(k)) & (t_u <= quiet_hi(k));
    else
        quiet_k = (t_u > quiet_lo(k)) & (t_u < quiet_hi(k));
    end
    if any(quiet_k)
        d_quiet_period_nis_roll_means(k)  = mean(nis_roll_u(quiet_k));
        d_quiet_period_nis_pitch_means(k) = mean(nis_pitch_u(quiet_k));
    end
end

% Per gust: only rising->falling pairs (active).
d_active_period_nis_roll_means  = nan(n_active, 1);
d_active_period_nis_pitch_means = nan(n_active, 1);
for k = 1:n_active
    active_k = (t_u >= t_d_active_re(k)) & (t_u <= t_d_active_fe(k));
    if any(active_k)
        d_active_period_nis_roll_means(k)  = mean(nis_roll_u(active_k));
        d_active_period_nis_pitch_means(k) = mean(nis_pitch_u(active_k));
    end
end

% Piecewise-constant mean series in time order: quiet, active, quiet, ...
% NaNs between segments keep plot() from drawing connecting diagonals.
n_seg = n_quiet + n_active;
t_pw = nan(3 * n_seg, 1);
nis_roll_pw  = nan(3 * n_seg, 1);
nis_pitch_pw = nan(3 * n_seg, 1);
for k = 1:n_quiet
    % Segment index: quiet k sits at positions 1,3,5,... in the interleaved timeline.
    iseg = 2*k - 1;
    i0 = 3*(iseg - 1) + 1;
    t_pw(i0:i0+1) = [quiet_lo(k); quiet_hi(k)];
    nis_roll_pw(i0:i0+1)  = d_quiet_period_nis_roll_means(k);
    nis_pitch_pw(i0:i0+1) = d_quiet_period_nis_pitch_means(k);
    if k <= n_active
        iseg_a = 2*k;
        i0a = 3*(iseg_a - 1) + 1;
        t_pw(i0a:i0a+1) = [t_d_active_re(k); t_d_active_fe(k)];
        nis_roll_pw(i0a:i0a+1)  = d_active_period_nis_roll_means(k);
        nis_pitch_pw(i0a:i0a+1) = d_active_period_nis_pitch_means(k);
    end
end

%% Compute NIS mean for each quiet and disturbed (gust active) period of the per-axis NIS
fprintf("####### NIS window means ######\n");
fprintf("Quiet period means (theory E[d^2]=1):\n");
for k = 1:n_quiet
    fprintf("  quiet %d (%.3f, %.3f) s: roll=%.3f  pitch=%.3f\n", k, ...
        quiet_lo(k), quiet_hi(k), ...
        d_quiet_period_nis_roll_means(k), d_quiet_period_nis_pitch_means(k));
end
fprintf("Disturbance-active period means (expect >> 1):\n");
for k = 1:n_active
    fprintf("  pulse %d [%.3f, %.3f] s: roll=%.3f  pitch=%.3f\n", k, ...
        t_d_active_re(k), t_d_active_fe(k), ...
        d_active_period_nis_roll_means(k), d_active_period_nis_pitch_means(k));
end
% Overall active/quiet means on the aligned disturb_u mask (sanity check).
fprintf("All quiet samples (disturb_u=0): roll mean=%.3f  pitch mean=%.3f\n", ...
    mean(nis_roll_u(~disturb_u)), mean(nis_pitch_u(~disturb_u)));
fprintf("All active samples (disturb_u=1): roll mean=%.3f  pitch mean=%.3f\n", ...
    mean(nis_roll_u(disturb_u)), mean(nis_pitch_u(disturb_u)));


%% Plot bar graphs of per-axis NIS per quiet/disturbed interval

% Plot quiet period NIS of pitch and roll
figure();
bar([d_quiet_period_nis_roll_means,d_quiet_period_nis_pitch_means]);
grid on;

title("Quiet Per-Axis NIS Means");
xlabel('Quiet Interval');
ylabel("NIS");
yline(1,'--r','LineWidth',1.5); % Plot expected value
legend("roll","pitch","E[d^2]=1");

% Plot disturbed period NIS of pitch and roll
figure();
y = [d_active_period_nis_roll_means,d_active_period_nis_pitch_means];
bar(y);
legend("roll","pitch");
title("Disturbed Per-Axis NIS Means");
xlabel('Disturbed Interval');
ylabel("NIS");
grid on;


%% Print lkf_attitude driver check parameters
fprintf("####### lkf_attitude Driver Check Params ######\n");
fprintf("lkf_attitude gate:    one-sided alpha=%.3f -> d2_thresh=%.2f\n", alpha_gate, gate_d2_thresh);
fprintf("lkf_attitude would-reject rate: roll=%.2f%%  pitch=%.2f%%  (of plotted filter updates)\n", ...
    100*mean(reject_roll), 100*mean(reject_pitch));

% Matches lkf_attitude_gate_acceleration() behavior: reject if d2 > GATE_ACCEL_D2_THRESH.
figure('Name', 'lkf_attitude driver outlier gate');

% Zoom near the gate so the threshold stays readable; large gust spikes clip above.
y_hi_gate = max(gate_d2_thresh * 3, 20);

subplot(2,1,1);
plot(t_u, nis_roll_u); hold on;
plot(t_u(reject_roll), nis_roll_u(reject_roll), 'r.', 'MarkerSize', 8);
if plot_nis_mean_piecewise == true
    plot(t_pw, nis_roll_pw, 'm--', 'LineWidth', 1.5);  % period mean (quiet + active)
end
yline(gate_d2_thresh, 'k--', 'LineWidth', 1.5);
if plot_nis_mean_piecewise == true
    legend('roll d^2', 'would reject', 'period mean', ...
        sprintf('gate=%.2f (alpha=%.3f)', gate_d2_thresh, alpha_gate));
else
    legend('roll d^2', 'would reject', ...
        sprintf('gate=%.2f (alpha=%.3f)', gate_d2_thresh, alpha_gate));
end
ylabel('NIS roll');
title(sprintf('Outlier gate (raw NIS): reject rate %.2f%% (spikes may clip)', 100*mean(reject_roll)));
grid on;
ylim([0, y_hi_gate]);
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

subplot(2,1,2);
plot(t_u, nis_pitch_u); hold on;
plot(t_u(reject_pitch), nis_pitch_u(reject_pitch), 'r.', 'MarkerSize', 8);
if plot_nis_mean_piecewise == true
    plot(t_pw, nis_pitch_pw, 'm--', 'LineWidth', 1.5);  % period mean (quiet + active)
end
yline(gate_d2_thresh, 'k--', 'LineWidth', 1.5);
if plot_nis_mean_piecewise == true
    legend('pitch d^2', 'would reject', 'period mean', ...
        sprintf('gate=%.2f (alpha=%.3f)', gate_d2_thresh, alpha_gate));
else
    legend('pitch d^2', 'would reject', ...
    sprintf('gate=%.2f (alpha=%.3f)', gate_d2_thresh, alpha_gate));
end
ylabel('NIS pitch');
xlabel('time (s)');
title(sprintf('Outlier gate (raw NIS): reject rate %.2f%% (spikes may clip)', 100*mean(reject_pitch)));
grid on;
ylim([0, y_hi_gate]);
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

sgtitle('Firmware-style one-sided accel gate (single-sample d^2)');


%% Plot IMU Data and the estimated and true pitch/roll angles (gating enabled)
figure();

% Create a 4-row by 1-column layout
tl = tiledlayout(4, 1);

nexttile();
plot(t, ax); hold on;
plot(t, ay); hold on;
plot(t, az); hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
legend('x', 'y', 'z');
ylabel('accel (g)');
%xlabel('time (sec)');
grid on;

nexttile();
plot(t, gx); hold on;
plot(t, gy); hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
legend('x', 'y');
ylabel('gyro (deg/s)');
%xlabel('time (sec)');
grid on;

nexttile();
plot(t, roll_truth); hold on;
plot(t, pitch_truth);
legend('roll (\phi)', 'pitch (\theta)');
ylabel('true angle (deg)');
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

nexttile();
plot(t, phi_roll); hold on;
plot(t, theta_pitch);
legend('roll (\phi)', 'pitch (\theta)');
ylabel('estimated angle (deg)');
xlabel('time (sec)');
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
sgtitle('Estimated vs. True Pitch/Roll Angles for given IMU data (gating enabled)')


%% Plot IMU Data and the estimated and true pitch/roll angles (gating enabled/disabled)
figure();

% Create a 4-row by 1-column layout
tl = tiledlayout(4, 1);

nexttile();
plot(t, ax); hold on;
plot(t, ay); hold on;
plot(t, az); hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
legend('x', 'y', 'z');
ylabel('accel (g)');
%xlabel('time (sec)');
grid on;

nexttile();
plot(t, gx); hold on;
plot(t, gy); hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
legend('x', 'y');
ylabel('gyro (deg/s)');
%xlabel('time (sec)');
grid on;

nexttile();
% Plot the roll angles
plot(t, roll_truth); hold on;
plot(t, phi_roll); hold on;
plot(t, phi_roll_no_gate, '--', "Color",[0 0 0 0.45]); hold on;
legend('true', 'estimated (gate on)','estimated (gate off)');
ylabel('roll angle (deg)');
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

nexttile();
% Plot the pitch angles
plot(t, pitch_truth); hold on;
plot(t, theta_pitch); hold on;
plot(t, theta_pitch_no_gate, '--', "Color",[0 0 0 0.45]); hold on;
legend('true', 'estimated (gate on)','estimated (gate off)');
ylabel('pitch angle (deg)');
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
sgtitle('Estimated vs. True Pitch/Roll Angles for Given IMU Data')

%% LKF Accuracy Evaluation

% Plot LKF accuracy
figure();
subplot(2,2,1);
% Plot roll estimated v actual
plot(t, roll_truth); hold on;
plot(t, phi_roll); hold on;
plot(t, phi_roll_no_gate,'--k', "Color",[0 0 0 0.50]);
ylabel("angle (deg)");
legend('true','estimated (gate)', 'estimated (no gate)');
title("Roll (\phi)");
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

subplot(2,2,2);
% Plot pitch estimated v actual
plot(t, pitch_truth); hold on;
plot(t, theta_pitch); hold on;
plot(t, theta_pitch_no_gate,'--k', "Color",[0 0 0 0.50]);
ylabel("angle (deg)");
legend('true','estimated (gate)', 'estimated (no gate)');
title("Pitch (\theta)");
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

subplot(2,2,3);
% Plot roll error
plot(t, roll_err); hold on;
plot(t, roll_err_no_gate); hold on;
%title(sprintf('Roll Error (RMSE: %0.4f deg)', roll_rmse) );
grid on;
ylabel("error (deg)");
title("Roll (\phi)");
legend(sprintf('gated (RMSE: %0.2f deg)',roll_rmse ),...
    sprintf('no gate (RMSE: %0.2f deg)',roll_rmse_no_gate) );
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

subplot(2,2,4);
% Plot pitch error
plot(t, pitch_err); hold on;
plot(t, pitch_err_no_gate); hold on;
ylabel("error (deg)");
legend(sprintf('gated (RMSE: %0.2f deg)',pitch_rmse ),...
    sprintf('no gate (RMSE: %0.2f deg)',pitch_rmse_no_gate) );
grid on;
hold on;
title("Pitch (\theta)");
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

sgtitle("LKF Attitude Accuracy");


%% Plot Per-Sample Roll NIS

lineWidth = 1.5;
yLimit = [0 gate_d2_thresh*3];
figure();
tl = tiledlayout(4, 1);

% Plot accel data
nexttile();
plot(t, ax); hold on;
plot(t, ay); hold on;
plot(t, az); hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
legend('x', 'y', 'z');
ylabel('accel (g)');
%xlabel('time (sec)');
grid on;

% Plot gyro data
nexttile();
plot(t, gx); hold on;
plot(t, gy); hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
legend('x', 'y');
ylabel('gyro (deg/s)');
%xlabel('time (sec)');
grid on;

% Plot the roll angles
nexttile();
plot(t, roll_truth); hold on;
plot(t, phi_roll); hold on;
plot(t, phi_roll_no_gate, '--', "Color",[0 0 0 0.45]); hold on;
legend('true', 'estimated (gate on)','estimated (gate off)');
ylabel('roll angle (deg)');
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);


% Plot Roll NIS
nexttile;
plot(t_u, nis_roll_u); hold on; % Plot per-sample NIS
plot(t_u(reject_roll), nis_roll_u(reject_roll), 'r.', 'MarkerSize', 8); hold on;    % Mark rejected samples
plot_disturb_active_region(t_d_active_re,t_d_active_fe); hold on;                   % Shade disturbed regions
yline(gate_d2_thresh, '--', 'LineWidth', lineWidth);
legend('d^2', sprintf('outlier (reject rate: %0.2f%%)',100*mean(reject_roll)), ...
        sprintf('gate=%.2f (alpha=%.3f)', gate_d2_thresh, alpha_gate));
ylabel("roll NIS");
ylim(yLimit);
grid on;

sgtitle("IMU Data, Roll Angle and Per-Sample Roll NIS");


%% Plot Per-Sample Pitch NIS
lineWidth = 1.5;
yLimit = [0 gate_d2_thresh*3];
figure();
tl = tiledlayout(4, 1);

% Plot accel data
nexttile();
plot(t, ax); hold on;
plot(t, ay); hold on;
plot(t, az); hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
legend('x', 'y', 'z');
ylabel('accel (g)');
%xlabel('time (sec)');
grid on;

% Plot gyro data
nexttile();
plot(t, gx); hold on;
plot(t, gy); hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);
legend('x', 'y');
ylabel('gyro (deg/s)');
%xlabel('time (sec)');
grid on;

% Plot the pitch angles
nexttile();
plot(t, pitch_truth); hold on;
plot(t, theta_pitch); hold on;
plot(t, theta_pitch_no_gate, '--', "Color",[0 0 0 0.45]); hold on;
legend('true', 'estimated (gate on)','estimated (gate off)');
ylabel('pitch angle (deg)');
grid on;
hold on;
plot_disturb_active_region(t_d_active_re,t_d_active_fe);

% Plot Pitch NIS
nexttile();
plot(t_u, nis_pitch_u); hold on; % Plot per-sample NIS
plot(t_u(reject_pitch), nis_pitch_u(reject_pitch), 'r.', 'MarkerSize', 8); hold on;    % Mark rejected samples
plot_disturb_active_region(t_d_active_re,t_d_active_fe); hold on;                     % Shade disturbed regions
yline(gate_d2_thresh, '--', 'LineWidth', lineWidth);
legend('d^2', sprintf('outlier (reject rate: %0.2f%%)',100*mean(reject_pitch)), ...
        sprintf('gate=%.2f (alpha=%.3f)', gate_d2_thresh, alpha_gate));
ylabel("pitch NIS");
ylim(yLimit);
grid on;
xlabel('time (sec)');
sgtitle("IMU Data, Pitch Angle and Per-Sample Pitch NIS");



%% Local Functions

%% Shade Disturbed Regions on IMU plots
% Shades the region on the time plot where the disturbance is active
function xr = plot_disturb_active_region(t_rise, t_fall)

if length(t_rise) == length(t_fall)
    for k = 1:numel(t_rise)
        % Shade amber color at 25 percent opacity
        % HandleVisibility=off makes it so legend() does not see it and
        % try to annotate it
        xr = xregion(t_rise(k), t_fall(k), 'FaceColor', '#FFBF00', 'FaceAlpha', 0.25,'HandleVisibility', 'off');
    end 
end
    
end % plot_disturb_active_region

%% Plot Chi-Squared Distributions

% N: Sample set size
% k: degrees of freedom
% alpha: critical value of chi squared psd used for gate
function plot_chi_squared_distributions(N,k,alpha)

chi2inv_ = @(p,k) 2*gammaincinv(p, k/2);

% Create pdf curve for gaussian
mu = 0;       % Mean
sigma = 1;    % Standard deviation

x = linspace(mu - 4*sigma, mu + 4*sigma, N);
% Create an ideal gaussian distribution pdf spanning +/- 4 standard deviation/sigma from the
% mean/mu
gaussian_pdf = (1 ./ (sigma * sqrt(2*pi))) .* exp(-0.5 * ((x - mu) ./ sigma).^2);
y_max = max(gaussian_pdf);              % Used for setting ylim of pdf/histogram plots so they are equal across data sets

%k_axis = 1;     % Singular normal
%k_sum = 2;      % Sum of normals

% Create k random set(s) of numbers of length N with a gaussian distribution
% (mean/mu = 0 and a standard deviation/sigma = 1)
z  = randn(N,k);    % size(z) = N x k

% Chi-Squared (Chi^2) Distribution: By definition, the sum of 
% the squares of k independent standard normal random variables follows 
% a χ² distribution with k degrees of freedom.
d2 = sum(z.^2,2);   % Sum across the columns (e.g. across normal distributions)

% Match parent-script firmware gate: one-sided alpha=0.001 (99.9% / 0.1% false-reject)
alpha_gate = alpha;
gate_d2 = chi2inv_(1 - alpha_gate, k);      % ~10.83 for k=1
fprintf('Pure test (k=%d): mean=%.3f (expect %d), frac>gate=%.3f (expect %.3f)\n', ...
        k, mean(d2), k, mean(d2 > gate_d2), alpha_gate);

mu_z = mean(z,1);   % Compute mean of each data set
sigma_z = std(z,1); % Compute standard deviation of each data set

% Plot the gaussian distribution(s) and the resultant chi squared
% distribution

lineWidth = 1.5;

figure();
% Create a 3-row by k-column layout
tl = tiledlayout(3, k);

% Plot gaussian data set(s)
for idx = 1:k
    nexttile;
    % Plot gaussian data set
    plot(z(:,idx));
    grid on;
    title(sprintf("N_{%d}(%0.4f,%0.4f)",idx, mu_z(idx), sigma_z(idx)));
    xlabel('x');
    ylabel('f(x)');
end

% Plot the histograms of each gaussian data set
for idx = 1:k
    nexttile;
    % Plot histogram
    histogram(z(:,idx), "Normalization","pdf");
    hold on;
    % Plot ideal gaussian pdf
    plot(x,gaussian_pdf,'--r', "LineWidth",lineWidth);
    title( sprintf("N_%d histogram vs. N(0,1) PDF",idx));
    ylabel('pdf');
    xlabel('x');
    grid on;
    ylim([0 y_max*1.1]);
end

% Plot the chi-squared distribution
nexttile([1, k]); % Plot on last row, across all columns
histogram(d2, 'Normalization','pdf','BinWidth',0.4); 
hold on;
plot_chi2_pdf(k, [], 'LineStyle','--','Color','r');   % theory chi-squared pdf for k degrees of freedom
xline(gate_d2, 'k--', 'LineWidth', lineWidth);
title(sprintf('d^2 histogram vs. \\chi_{%d}^2 PDF', k));
xlabel('d^2'); ylabel('pdf');
legend('samples', sprintf('\\chi_{%d}^2 pdf',k), ...
       sprintf('gate=%.2f (alpha=%.3f)', gate_d2, alpha_gate));

end % plot_chi_squared_distributions
