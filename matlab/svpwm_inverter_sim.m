%% =======================================================================
%  svpwm_inverter_sim.m  --  3-phase SVPWM inverter, LC filter, RL bench load
%  -----------------------------------------------------------------------
%  Companion model for the FPGA core in fpga_verilog/.  Every equation used
%  here is reproduced in fixed point by svpwm_generator.v, so the two can be
%  compared sample for sample.
%
%  Chain:  Vref -> Clarke/Park -> sector + dwell times T1,T2,T0
%          -> three leg duties -> triangular carrier comparators
%          -> 2-level IGBT bridge (Vab,Vbc,Vca) -> LC filter -> RL load
%          -> FFT, THD.
%
%  Compatibility: MathWorks MATLAB R2024b and GNU Octave 8+ (verified on
%  Octave 11.1).  No toolboxes are used.
%
%  Run from the repository root:
%      octave --no-gui matlab/svpwm_inverter_sim.m
%  Produces:
%      assets/data/svpwm_waveforms.csv   (2 fundamental cycles, 5 us grid)
%      assets/data/svpwm_spectrum.csv    (line spectrum of the load current)
%      assets/data/svpwm_summary.txt     (machine-readable key results)
%      console report with dwell times and THD
% =======================================================================

thisdir = fileparts(mfilename('fullpath'));
if isempty(thisdir); thisdir = pwd; end
addpath(thisdir);
clear; close all; clc;
thisdir = fileparts(mfilename('fullpath'));
if isempty(thisdir); thisdir = pwd; end
addpath(thisdir);

%% ------------------------- 1. Ratings -----------------------------------
Vdc   = 400;        % DC bus voltage                              [V]
f1    = 50;         % fundamental output frequency                [Hz]
fs    = 10e3;       % SVPWM carrier frequency                     [Hz]
Ts    = 1/fs;       % carrier period                              [s]
m_idx = 0.90;       % modulation index m = sqrt(3)*|Vref|/Vdc (linear < 1.1547)

Lf    = 5e-3;       % filter inductor per phase                   [H]
Cf    = 10e-6;      % filter capacitor per phase                  [F]
Rload = 20;         % load resistance per phase                   [Ohm]
Lload = 20e-3;      % load inductance per phase                   [H]

t_end = 0.20;       % total simulated time                        [s]
dt    = 1e-6;       % fixed step = 100 steps per carrier period   [s]
N     = round(t_end/dt);
t     = (0:N-1).'*dt;

Vpk   = m_idx*Vdc/sqrt(3);           % reference vector peak (phase) [V]
f_res = 1/(2*pi*sqrt(Lf*Cf));        % LC resonance                  [Hz]

fprintf('\n=== SVPWM inverter simulation ===\n');
fprintf('Vdc %6.1f V | f1 %5.1f Hz | fs %5.1f kHz | m %.3f | Vref peak %6.1f V\n', ...
        Vdc, f1, fs/1e3, m_idx, Vpk);
fprintf('LC filter: Lf %.2f mH, Cf %.1f uF -> resonance %5.0f Hz\n', ...
        Lf*1e3, Cf*1e6, f_res);

%% ------------------- 2. Clarke / Park transforms ------------------------
% The inverter is a three-wire system, so i0 = 0 and the zero-sequence leg
% of the Clarke matrix carries no current.  Amplitude-invariant form:
%     [alpha; beta] = 2/3 [ 1  -1/2  -1/2 ; 0  sqrt(3)/2  -sqrt(3)/2 ] [a;b;c]
%     [d; q]        = [ cos(wt)  sin(wt) ; -sin(wt)  cos(wt) ] [alpha; beta]
ang = (2*pi*f1*t).';                               % 1 x N electrical angle [rad]
vref_abc = [ Vpk*cos(ang) ; Vpk*cos(ang-2*pi/3) ; Vpk*cos(ang+2*pi/3) ];
[v_al, v_be] = clarke_abc(vref_abc);
[v_d,  v_q ] = park_dq(v_al, v_be, ang);
fprintf('Clarke |alpha+jbeta| mean %7.3f V | Park |d+jq| mean %7.3f V (expected %.3f)\n', ...
        mean(hypot(v_al, v_be)), mean(hypot(v_d, v_q)), Vpk);
assert(abs(mean(hypot(v_d, v_q)) - Vpk) < 0.01*Vpk, ...
       'Park transform is not amplitude invariant');

%% --------------------- 3. SVPWM modulation ------------------------------
[duty, sector, T1, T2, T0] = svpwm_duty(ang, m_idx);

% The leg duties must stay inside [0,1] for every point of the linear range.
assert(min(duty(:)) >= -1e-9 && max(duty(:)) <= 1+1e-9, ...
       'duty cycle left [0,1] - reduce m or fix the sector table');

%% --------------- 4. Triangular carrier and gate signals -----------------
frac = mod(t/Ts, 1);
tri  = 1 - 2*min(frac, 1-frac);      % 1 -> 0 -> 1, centre aligned
sw   = duty > tri.';                 % 3 x N logical switching states

%% ----------------- 5. Two-level bridge voltages -------------------------
% Phase-to-neutral of the inverter, referred to the load star point, and
% the three line-to-line voltages across the bridge output.
van = Vdc/3*(2*sw(1,:) - sw(2,:) - sw(3,:)).';
vbn = Vdc/3*(2*sw(2,:) - sw(1,:) - sw(3,:)).';
vcn = Vdc/3*(2*sw(3,:) - sw(1,:) - sw(2,:)).';
Vab = Vdc*(sw(1,:).' - sw(2,:).');
Vbc = Vdc*(sw(2,:).' - sw(3,:).');
Vca = Vdc*(sw(3,:).' - sw(1,:).');

%% ---------------- 6. LC filter + RL load state space --------------------
% x = [ i_filter(3) ; v_cap(3) ; i_load(3) ]
%   Lf d(i_f)/dt = van - v_c
%   Cf d(v_c)/dt = i_f - i_l
%   Ll d(i_l)/dt = v_c - Rl i_l
A = zeros(9,9);
D = eye(3);
A(1:3,4:6) = -1/Lf*D;
A(4:6,1:3) =  1/Cf*D;
A(4:6,7:9) = -1/Cf*D;
A(7:9,4:6) =  1/Lload*D;
A(7:9,7:9) = -Rload/Lload*D;
B = zeros(9,3);
B(1:3,1:3) = 1/Lf*D;

% Exact zero-order-hold discretisation: no numerical damping and no
% step-size dependence of the filter poles.
Ad = expm(A*dt);
Bd = (A\(Ad-eye(9)))*B;

x   = zeros(9,1);
i_f = zeros(N,3);  v_c = zeros(N,3);  i_l = zeros(N,3);
M   = [Ad, Bd];
for k = 1:N
    x = M*[x; van(k); vbn(k); vcn(k)];
    i_f(k,:) = x(1:3).';
    v_c(k,:) = x(4:6).';
    i_l(k,:) = x(7:9).';
end

%% -------------------------- 7. FFT / THD --------------------------------
win  = (t >= t_end-0.10);          % last 100 ms = 5 fundamental cycles
xw   = i_l(win,1);                 % phase-A load current
nw   = numel(xw);
df   = 1/(nw*dt);                  % 10 Hz bins
X    = fft(xw);
X    = X(1:floor(nw/2)+1);
mag  = 2*abs(X)/nw;
freq = (0:numel(mag)-1).'*df;

hmax = min(400, floor((nw/2*df)/f1));      % 400th harmonic = 20 kHz
hidx = round((1:hmax).'*f1/df) + 1;        % bin index of each harmonic
harm = mag(hidx);
THD_i = sqrt(sum(harm(2:end).^2))/harm(1)*100;

xw_f = i_f(win,1);                          % bridge-side (unfiltered) current
Xf   = fft(xw_f);  Xf = Xf(1:floor(nw/2)+1);
magf = 2*abs(Xf)/nw;
THD_if = sqrt(sum(magf(hidx(2:end)).^2))/magf(hidx(1))*100;

vab_w = Vab(win);                           % inverter line voltage
Xv = fft(vab_w); Xv = Xv(1:floor(nw/2)+1);
magv = 2*abs(Xv)/nw;
THD_v = sqrt(sum(magv(hidx(2:end)).^2))/magv(hidx(1))*100;

I1 = harm(1);                               % fundamental amplitude [A]
% Analytic check: the fundamental sees the filter inductor in series with
% the load, and the capacitor at 50 Hz is nearly an open circuit.
Zload = abs(Rload + 1j*2*pi*f1*(Lf + Lload));
I1_expected = Vpk/Zload;

%% ------------------------- 8. Report ------------------------------------
sec1  = sector(1:round(1/(f1*dt)));
order = sec1([true, diff(sec1)~=0]);
fprintf('\nSector sequence over one fundamental period:');
fprintf(' %d', order); fprintf('\n');
fprintf('Dwell check: max(T1+T2+T0) = %.6f, max(T1+T2) = %.6f\n', ...
        max(T1+T2+T0), max(T1+T2));
fprintf('\nFundamental current (phase A):  %.3f A rms, expected %.3f A rms\n', ...
        I1/sqrt(2), I1_expected/sqrt(2));
fprintf('THD  load current   (h2..h%d, %4.1f kHz): %6.2f %%\n', hmax, hmax*f1/1e3, THD_i);
fprintf('THD  bridge current (h2..h%d, %4.1f kHz): %6.2f %%\n', hmax, hmax*f1/1e3, THD_if);
fprintf('THD  line voltage   (h2..h%d, %4.1f kHz): %6.2f %%\n', hmax, hmax*f1/1e3, THD_v);

%% ---------------------- 9. Export for plotting --------------------------
outdir = fullfile(thisdir, '..', 'assets', 'data');
if ~exist(outdir, 'dir'); mkdir(outdir); end

% Two fundamental cycles in steady state (the last 40 ms) on a 5 us grid
kk = (N - round(2/(f1*dt)) + 1):N;
kw = kk(1:5:end);
M1 = [ (t(kw)-t(kk(1)))*1e3, duty(:,kw).', sector(kw).', double(sw(:,kw)).', ...
       van(kw), vbn(kw), vcn(kw), i_l(kw,1), i_l(kw,2), i_l(kw,3), ...
       v_c(kw,1), i_f(kw,1) ];
fid = fopen(fullfile(outdir,'svpwm_waveforms.csv'),'w');
fprintf(fid, ['t_ms,duty_a,duty_b,duty_c,sector,sw_a,sw_b,sw_c,' ...
              'van,vbn,vcn,ia,ib,ic,va,ia_bridge\n']);
fprintf(fid, ['%.6f,%.6f,%.6f,%.6f,%d,%d,%d,%d,' ...
              '%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n'], M1.');
fclose(fid);

fid = fopen(fullfile(outdir,'svpwm_spectrum.csv'),'w');
fprintf(fid, 'harmonic,freq_hz,current_a\n');
fprintf(fid, '%d,%.1f,%.6f\n', [(1:hmax).', (1:hmax).'*f1, harm].');
fclose(fid);

fid = fopen(fullfile(outdir,'svpwm_summary.txt'),'w');
fprintf(fid, 'THD_load_current_pct %.4f\n', THD_i);
fprintf(fid, 'THD_bridge_current_pct %.4f\n', THD_if);
fprintf(fid, 'THD_line_voltage_pct %.4f\n', THD_v);
fprintf(fid, 'I1_peak_A %.4f\n', I1);
fprintf(fid, 'I1_expected_peak_A %.4f\n', I1_expected);
fprintf(fid, 'sectors %d %d %d %d %d %d\n', order);
fprintf(fid, 'maxT1T2 %.6f\n', max(T1+T2));
fprintf(fid, 'f_resonance_Hz %.1f\n', f_res);
fclose(fid);

fprintf('\nwrote %s\n', fullfile(outdir,'svpwm_waveforms.csv'));
fprintf('wrote %s\n', fullfile(outdir,'svpwm_spectrum.csv'));
fprintf('wrote %s\n', fullfile(outdir,'svpwm_summary.txt'));
